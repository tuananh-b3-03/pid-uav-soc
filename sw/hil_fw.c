/*==============================================================================
 * File        : hil_fw.c
 * Project     : PID-UAV-SoC
 * Description : Firmware HIL (Tuần 9). SoC là "flight controller", host (hil/hil_host.py)
 *               giữ plant. Mỗi bước host gửi setpoint + giá trị gyro 3 trục, firmware
 *               tính 3 kênh trên PID Engine và trả u. Chạy lock-step (không cần thời
 *               gian thực): tiêu chí REQ-07 là trùng bit với Golden.
 *
 * Khung UART (little-endian), docs/decisions.md D22:
 *   0xA5 | TYPE | LEN | payload[LEN] | CRC8      CRC-8 poly 0x07, init 0, trên TYPE, LEN, payload
 *   Host -> SoC                         SoC -> host (TYPE | 0x80)
 *     0x01 PING   LEN 0                   0x81  ID(4) VER(1) BAUDDIV(2)
 *     0x02 CFG    LEN 100                 0x82  STATUS(4)
 *                 MODE(4): bit AW_EN[10:8], D_SRC[14:12] của CTRL
 *                 cfg[3][8] x int32: kp ki_ts kd_a kd_b out_max out_min i_max i_min
 *                 -> ghi cấu hình, SOFT_RST cả 3 kênh
 *     0x03 STEP   LEN 26                  0x83  SEQ(2) U[3](12) STATUS(4) CYC(2) CYCLE_LAST(1)
 *                 SEQ(2) R[3](12) Y[3](12)       CYC = chu kỳ CPU từ ghi SP đến đọc xong OUT
 *     0x04 RESET  LEN 0                   0x84  STATUS(4)          (SOFT_RST, giữ cấu hình)
 *     0x05 CFG_LIVE LEN 100               0x85  STATUS(4)          (như CFG nhưng KHÔNG SOFT_RST: I, D,
 *                                                                   Y_PREV, FIRST giữ nguyên; Tuần 11)
 *   Lúc khởi động: 0x80 READY (LEN 0).  Lỗi: 0xFF ERR, payload CODE(1) TYPE(1).
 *
 * Build:  board   make -B SRCS_C=hil_fw.c                         (115200 baud)
 *         ModelSim make -B SRCS_C=hil_fw.c EXTRA=-DHIL_BAUDDIV=8  (8 chu kỳ/bit, chỉ mô phỏng)
 * LEDR: [8:0] = số bước / 64, [9] = có lỗi.
 *============================================================================*/
#include <stdint.h>
#include "soc.h"
#include "pid_hw.h"

#ifndef HIL_BAUDDIV
#define HIL_BAUDDIV   434u              /* 115200 @ 50 MHz */
#endif
#define HIL_VERSION   2u
#define HIL_SYNC      0xA5u
#define HIL_MAXLEN    100u

enum { T_PING = 0x01, T_CFG = 0x02, T_STEP = 0x03, T_RESET = 0x04, T_CFG_LIVE = 0x05,
       T_READY = 0x80, T_ERR = 0xFF };
enum { E_CRC = 1, E_LEN = 2, E_TYPE = 3, E_OVERRUN = 4, E_NOPID = 5 };

#define LEN_CFG   100u
#define LEN_STEP  26u
#define MODE_MASK (PID_CTRL_AW_EN | PID_CTRL_D_SRC)

/* CRC-8, poly x^8 + x^2 + x + 1 (0x07), init 0, không đảo bit */
static const uint8_t crc8_tab[256] = {
    0x00, 0x07, 0x0e, 0x09, 0x1c, 0x1b, 0x12, 0x15, 0x38, 0x3f, 0x36, 0x31,
    0x24, 0x23, 0x2a, 0x2d, 0x70, 0x77, 0x7e, 0x79, 0x6c, 0x6b, 0x62, 0x65,
    0x48, 0x4f, 0x46, 0x41, 0x54, 0x53, 0x5a, 0x5d, 0xe0, 0xe7, 0xee, 0xe9,
    0xfc, 0xfb, 0xf2, 0xf5, 0xd8, 0xdf, 0xd6, 0xd1, 0xc4, 0xc3, 0xca, 0xcd,
    0x90, 0x97, 0x9e, 0x99, 0x8c, 0x8b, 0x82, 0x85, 0xa8, 0xaf, 0xa6, 0xa1,
    0xb4, 0xb3, 0xba, 0xbd, 0xc7, 0xc0, 0xc9, 0xce, 0xdb, 0xdc, 0xd5, 0xd2,
    0xff, 0xf8, 0xf1, 0xf6, 0xe3, 0xe4, 0xed, 0xea, 0xb7, 0xb0, 0xb9, 0xbe,
    0xab, 0xac, 0xa5, 0xa2, 0x8f, 0x88, 0x81, 0x86, 0x93, 0x94, 0x9d, 0x9a,
    0x27, 0x20, 0x29, 0x2e, 0x3b, 0x3c, 0x35, 0x32, 0x1f, 0x18, 0x11, 0x16,
    0x03, 0x04, 0x0d, 0x0a, 0x57, 0x50, 0x59, 0x5e, 0x4b, 0x4c, 0x45, 0x42,
    0x6f, 0x68, 0x61, 0x66, 0x73, 0x74, 0x7d, 0x7a, 0x89, 0x8e, 0x87, 0x80,
    0x95, 0x92, 0x9b, 0x9c, 0xb1, 0xb6, 0xbf, 0xb8, 0xad, 0xaa, 0xa3, 0xa4,
    0xf9, 0xfe, 0xf7, 0xf0, 0xe5, 0xe2, 0xeb, 0xec, 0xc1, 0xc6, 0xcf, 0xc8,
    0xdd, 0xda, 0xd3, 0xd4, 0x69, 0x6e, 0x67, 0x60, 0x75, 0x72, 0x7b, 0x7c,
    0x51, 0x56, 0x5f, 0x58, 0x4d, 0x4a, 0x43, 0x44, 0x19, 0x1e, 0x17, 0x10,
    0x05, 0x02, 0x0b, 0x0c, 0x21, 0x26, 0x2f, 0x28, 0x3d, 0x3a, 0x33, 0x34,
    0x4e, 0x49, 0x40, 0x47, 0x52, 0x55, 0x5c, 0x5b, 0x76, 0x71, 0x78, 0x7f,
    0x6a, 0x6d, 0x64, 0x63, 0x3e, 0x39, 0x30, 0x37, 0x22, 0x25, 0x2c, 0x2b,
    0x06, 0x01, 0x08, 0x0f, 0x1a, 0x1d, 0x14, 0x13, 0xae, 0xa9, 0xa0, 0xa7,
    0xb2, 0xb5, 0xbc, 0xbb, 0x96, 0x91, 0x98, 0x9f, 0x8a, 0x8d, 0x84, 0x83,
    0xde, 0xd9, 0xd0, 0xd7, 0xc2, 0xc5, 0xcc, 0xcb, 0xe6, 0xe1, 0xe8, 0xef,
    0xfa, 0xfd, 0xf4, 0xf3,
};

static uint8_t  rxb[HIL_MAXLEN];
static uint8_t  txb[24];
static uint32_t mode = PID_HW_MODE;
static uint32_t n_steps;
static uint32_t had_err;

static inline uint8_t rx_byte(void)
{
    while (!(UART_STATUS & UART_RX_VALID)) { }
    return (uint8_t)UART_RXDATA;
}

static inline void tx_byte(uint8_t b)
{
    while (!(UART_STATUS & UART_TX_READY)) { }
    UART_TXDATA = b;
}

static inline uint32_t rd32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static inline void wr32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)v;  p[1] = (uint8_t)(v >> 8);  p[2] = (uint8_t)(v >> 16);  p[3] = (uint8_t)(v >> 24);
}

static void tx_frame(uint8_t type, const uint8_t *p, uint32_t n)
{
    uint8_t c = crc8_tab[type];
    c = crc8_tab[c ^ (uint8_t)n];
    tx_byte(HIL_SYNC);
    tx_byte(type);
    tx_byte((uint8_t)n);
    for (uint32_t i = 0; i < n; i++) {
        tx_byte(p[i]);
        c = crc8_tab[c ^ p[i]];
    }
    tx_byte(c);
}

static void tx_err(uint8_t code, uint8_t type)
{
    txb[0] = code;
    txb[1] = type;
    had_err = 1;
    tx_frame(T_ERR, txb, 2);
}

static void tx_status(uint8_t type)
{
    wr32(txb, PID_STATUS);
    tx_frame(type | 0x80u, txb, 4);
}

static void do_cfg(uint8_t type)
{
    int32_t cfg[8];
    const uint8_t *p = rxb + 4;
    for (uint32_t k = 0; k < 3; k++) {
        for (uint32_t j = 0; j < 8; j++, p += 4)
            cfg[j] = (int32_t)rd32(p);
        pid_hw_config(k, cfg);
    }
    mode = rd32(rxb) & MODE_MASK;
    if (type == T_CFG) {
        PID_CTRL = mode | PID_HW_EN(7u) | PID_CTRL_SOFT_RST;
        PID_STATUS = PID_STATUS_DONE | PID_STATUS_START_ERR | PID_STATUS_WERR; /* W1C */
    }
    /* CFG_LIVE: MODE mới có hiệu lực ở lần START kế tiếp (CTRL được ghi lại cùng START trong do_step) */
    tx_status(type);
}

static void do_step(void)
{
    const uint8_t *p = rxb + 2;
    int32_t r0 = (int32_t)rd32(p),      r1 = (int32_t)rd32(p + 4),  r2 = (int32_t)rd32(p + 8);
    int32_t y0 = (int32_t)rd32(p + 12), y1 = (int32_t)rd32(p + 16), y2 = (int32_t)rd32(p + 20);

    uint32_t t0 = cycles();
    PID_SP(0) = r0;  PID_MEAS(0) = y0;
    PID_SP(1) = r1;  PID_MEAS(1) = y1;
    PID_SP(2) = r2;  PID_MEAS(2) = y2;
    PID_CTRL = mode | PID_HW_EN(7u) | PID_CTRL_START;
    uint32_t st = pid_hw_wait();
    uint32_t u0 = PID_OUT(0), u1 = PID_OUT(1), u2 = PID_OUT(2);
    uint32_t t1 = cycles();
    if (st == 0u)                       /* quá hạn chờ: trả STATUS hiện tại (DONE = 0) */
        st = PID_STATUS;

    txb[0] = rxb[0];
    txb[1] = rxb[1];
    wr32(txb + 2, u0);
    wr32(txb + 6, u1);
    wr32(txb + 10, u2);
    wr32(txb + 14, st);
    uint32_t dt = t1 - t0;
    if (dt > 0xFFFFu) dt = 0xFFFFu;
    txb[18] = (uint8_t)dt;
    txb[19] = (uint8_t)(dt >> 8);
    txb[20] = (uint8_t)PID_CYCLE_LAST;
    tx_frame(T_STEP | 0x80u, txb, 21);

    if (!(st & PID_STATUS_DONE) || (st & (PID_STATUS_START_ERR | PID_STATUS_WERR)))
        had_err = 1;
    n_steps++;
    GPIO_OUT = ((n_steps >> 6) & 0x1FFu) | (had_err << 9);
}

int main(void)
{
    UART_BAUDDIV = HIL_BAUDDIV;
    UART_STATUS = UART_RX_OVERRUN | UART_RX_FRAME;      /* xóa cờ sticky */
    while (UART_STATUS & UART_RX_VALID)
        (void)UART_RXDATA;
    GPIO_OUT = 0;

    const int have_pid = pid_hw_present();
    if (have_pid)
        PID_CTRL = mode | PID_HW_EN(7u) | PID_CTRL_SOFT_RST;
    tx_frame(T_READY, txb, 0);

    for (;;) {
        while (rx_byte() != HIL_SYNC) { }
        uint8_t type = rx_byte();
        uint8_t len = rx_byte();
        uint8_t c = crc8_tab[crc8_tab[type] ^ len];
        if (len > HIL_MAXLEN) {
            tx_err(E_LEN, type);
            continue;
        }
        for (uint32_t i = 0; i < len; i++) {
            uint8_t b = rx_byte();
            rxb[i] = b;
            c = crc8_tab[c ^ b];
        }
        uint8_t chk = rx_byte();

        if (UART_STATUS & UART_RX_OVERRUN) {
            UART_STATUS = UART_RX_OVERRUN | UART_RX_FRAME;
            tx_err(E_OVERRUN, type);
            continue;
        }
        if (chk != c) {
            tx_err(E_CRC, type);
            continue;
        }
        if (!have_pid) {
            tx_err(E_NOPID, type);
            continue;
        }
        switch (type) {
        case T_PING:
            if (len != 0u) { tx_err(E_LEN, type); break; }
            wr32(txb, PID_ID);
            txb[4] = HIL_VERSION;
            txb[5] = (uint8_t)HIL_BAUDDIV;
            txb[6] = (uint8_t)(HIL_BAUDDIV >> 8);
            tx_frame(T_PING | 0x80u, txb, 7);
            break;
        case T_CFG:
        case T_CFG_LIVE:
            if (len != LEN_CFG) { tx_err(E_LEN, type); break; }
            do_cfg(type);
            break;
        case T_STEP:
            if (len != LEN_STEP) { tx_err(E_LEN, type); break; }
            do_step();
            break;
        case T_RESET:
            if (len != 0u) { tx_err(E_LEN, type); break; }
            PID_CTRL = mode | PID_HW_EN(7u) | PID_CTRL_SOFT_RST;
            tx_status(T_RESET);
            break;
        default:
            tx_err(E_TYPE, type);
            break;
        }
    }
}
