/*==============================================================================
 * File        : ledtest.c
 * Project     : PID-UAV-SoC
 * Description : Kiểm board DE10-Standard KHÔNG cần UART (Tuần 10, D25).
 *
 *   Lúc khởi động firmware chạy 64 vòng PID Engine thật (cùng vector bench_vectors.h
 *   và cùng cách đo với sw/pid_test.c, F7), rồi hiển thị kết quả trên LEDR. Công tắc SW
 *   chọn chế độ hiển thị; KEY[0] = reset (chạy lại từ đầu). Ngoài ra firmware in một
 *   dòng "LEDTEST,..." ra UART (không cần có máy nhận) để dùng khi đã có adapter và để
 *   kiểm trong ModelSim.
 *
 *   SW[9:8]
 *     1x  LEDR theo SW (kiểm công tắc và 10 LED)
 *     00  SỐ ĐO: SW[3:0] chọn mục (bảng dưới), SW[4] = 0 byte thấp, 1 byte cao
 *             LEDR[7:0] = byte của mục đã chọn
 *             LEDR[8]   = nhịp tim, đổi trạng thái mỗi 0.5 s (firmware còn chạy)
 *             LEDR[9]   = sáng khi toàn bộ kiểm tra đạt
 *     01  MẪU THỬ LED: SW[7:6] = 00 nhấp nháy 1 Hz (sáng 1 s, tắt 1 s, đo bằng đồng hồ bấm giờ)
 *                               01 chạy đèn 5 bước/s
 *                               10 sáng hết
 *                               11 tắt hết
 *
 *   Mục SW[3:0] (16 bit; kỳ vọng ModelSim / board):
 *      0  ID[15:0]                 0x4410
 *      1  ID[31:16]                0x5049
 *      2  CYCLE_LAST 3 kênh        42 (3·PID_CYC_PER_CH)
 *      3  CYCLE_LAST 1 kênh        14 (PID_CYC_PER_CH)
 *      4  HW3 nhỏ nhất (chu kỳ)    69   (REQ-05)
 *      5  HW3 lớn nhất             69
 *      6  HW1 nhỏ nhất             26
 *      7  HW1 lớn nhất             26
 *      8  số u sai của HW3         0
 *      9  số u sai của HW1         0
 *     10  lỗi STATUS               0
 *     11  CYCLE_LAST sai          0
 *     12  overhead một cặp đọc bộ đếm (chỉ để tham khảo)
 *     13  số bước mỗi bài          64
 *     14  tổng lỗi                 0  (0 = đạt, giống PIDTEST PASS)
 *     15  mẫu đối chứng            0xA55A (byte thấp 0x5A, byte cao 0xA5: kiểm dây LEDR)
 *============================================================================*/
#include <stdint.h>
#include "soc.h"
#include "pid_hw.h"
#include "bench_vectors.h"

#define N_ITEMS   16u
#define SEC_CYC   50000000u        /* 1 s ở 50 MHz */
#define HB_CYC    25000000u        /* nhịp tim 0.5 s */
#define CHASE_CYC 10000000u        /* 0.2 s mỗi bước chạy đèn */

static uint32_t items[N_ITEMS];
static uint32_t pass;

static void uart_putu(uint32_t v)
{
    char buf[11];
    int k = 0;
    do { buf[k++] = (char)('0' + v % 10u); v /= 10u; } while (v);
    while (k) uart_putc(buf[--k]);
}

static uint32_t calib_pair(void)
{
    uint32_t best = 0xFFFFFFFFu;
    for (int k = 0; k < 16; k++) {
        uint32_t t0 = cycles();
        uint32_t t1 = cycles();
        if (t1 - t0 < best) best = t1 - t0;
    }
    return best;
}

static uint32_t check_status(uint32_t st)
{
    if (st == 0u || (st & (PID_STATUS_START_ERR | PID_STATUS_WERR))) {
        PID_STATUS = PID_STATUS_START_ERR | PID_STATUS_WERR;   /* W1C */
        return 1u;
    }
    return 0u;
}

static void measure(void)
{
    uint32_t hw3_min = 0xFFFFFFFFu, hw3_max = 0u, hw1_min = 0xFFFFFFFFu, hw1_max = 0u;
    uint32_t err3 = 0u, err1 = 0u, status_err = 0u, cyc_bad = 0u;
    uint32_t cyc3 = 0u, cyc1 = 0u, ovh = 0u, total;
    uint32_t id = PID_ID;
    int32_t u[3];

    if (pid_hw_present()) {
        for (uint32_t ch = 0; ch < 3u; ch++)
            pid_hw_config(ch, bv_cfg[ch]);
        ovh = calib_pair();

        /* HW3: một vòng 3 kênh */
        pid_hw_soft_reset(7u);
        const int32_t *pr = bv_r[0], *py = bv_y[0], *pu = bv_u[0];
        for (int k = 0; k < BV_N; k++, pr += 3, py += 3, pu += 3) {
            uint32_t t0 = cycles();
            uint32_t st = pid_hw_step3(pr, py, u);
            uint32_t t1 = cycles();
            uint32_t c = (t1 - t0 > ovh) ? t1 - t0 - ovh : 0u;
            if (c < hw3_min) hw3_min = c;
            if (c > hw3_max) hw3_max = c;
            status_err += check_status(st);
            for (int ch = 0; ch < 3; ch++)
                if (u[ch] != pu[ch]) err3++;
            cyc3 = PID_CYCLE_LAST;
            if (cyc3 != 3u * PID_CYC_PER_CH) cyc_bad++;
        }

        /* HW1: kênh roll */
        pid_hw_soft_reset(1u);
        pr = bv_r[0]; py = bv_y[0]; pu = bv_u[0];
        for (int k = 0; k < BV_N; k++, pr += 3, py += 3, pu += 3) {
            int32_t r = pr[0], y = py[0], u1;
            uint32_t t0 = cycles();
            uint32_t st = pid_hw_step1(0u, r, y, &u1);
            uint32_t t1 = cycles();
            uint32_t c = (t1 - t0 > ovh) ? t1 - t0 - ovh : 0u;
            if (c < hw1_min) hw1_min = c;
            if (c > hw1_max) hw1_max = c;
            status_err += check_status(st);
            if (u1 != pu[0]) err1++;
            cyc1 = PID_CYCLE_LAST;
            if (cyc1 != PID_CYC_PER_CH) cyc_bad++;
        }
    } else {
        hw3_min = 0u; hw1_min = 0u;
    }

    total = err3 + err1 + status_err + cyc_bad + (pid_hw_present() ? 0u : 1u);
    pass = (total == 0u) ? 1u : 0u;

    items[0]  = id & 0xFFFFu;
    items[1]  = id >> 16;
    items[2]  = cyc3;
    items[3]  = cyc1;
    items[4]  = hw3_min;
    items[5]  = hw3_max;
    items[6]  = hw1_min;
    items[7]  = hw1_max;
    items[8]  = err3;
    items[9]  = err1;
    items[10] = status_err;
    items[11] = cyc_bad;
    items[12] = ovh;
    items[13] = BV_N;
    items[14] = total;
    items[15] = 0xA55Au;

    /* Một dòng UART, thứ tự giống bảng mục (ID in thập phân) */
    uart_puts("\r\nLEDTEST,id,cyc3,cyc1,hw3_min,hw3_max,hw1_min,hw1_max,err3,err1,status_err,cyc_bad,ovh,n,total\r\nLEDTEST,");
    uart_putu(id);
    for (uint32_t i = 2; i <= 14u; i++) {
        uart_putc(',');
        uart_putu(items[i]);
    }
    uart_puts(pass ? "\r\nLEDTEST PASS\r\n" : "\r\nLEDTEST FAIL\r\n");
}

/* 1 nếu đã qua `period` chu kỳ kể từ *t (cộng đúng period: không trôi), rồi dời mốc */
static int tick(uint32_t *t, uint32_t period, uint32_t now)
{
    uint32_t d = now - *t;
    if (d < period) return 0;
    *t = (d >= (period << 1)) ? now : *t + period;
    return 1;
}

int main(void)
{
    GPIO_OUT = 0x001u;                       /* đang đo */
    measure();

    uint32_t hb_t, blink_t, chase_t, hb = 0u, blink = 0u, pos = 0u;
    hb_t = blink_t = chase_t = cycles();

    for (;;) {
        uint32_t sw  = GPIO_IN & 0x3FFu;
        uint32_t now = cycles();
        uint32_t led;

        if (sw & 0x200u) {                                   /* SW9 = 1: LEDR theo SW */
            led = sw;
        } else if (!(sw & 0x100u)) {                         /* 00: số đo */
            if (tick(&hb_t, HB_CYC, now)) hb ^= 1u;
            uint32_t v = items[sw & 0xFu];
            if (sw & 0x10u) v >>= 8;
            led = (v & 0xFFu) | (hb << 8) | (pass << 9);
        } else {                                             /* 01: mẫu thử LED */
            switch ((sw >> 6) & 3u) {
            case 0:
                if (tick(&blink_t, SEC_CYC, now)) blink ^= 1u;
                led = blink ? 0x3FFu : 0u;
                break;
            case 1:
                if (tick(&chase_t, CHASE_CYC, now)) {
                    pos++;
                    if (pos >= 10u) pos = 0u;
                }
                led = 1u << pos;
                break;
            case 2:  led = 0x3FFu; break;
            default: led = 0u;     break;
            }
        }
        GPIO_OUT = led;
    }
    return 0;
}
