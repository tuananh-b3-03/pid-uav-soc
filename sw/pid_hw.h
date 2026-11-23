/*==============================================================================
 * File        : pid_hw.h
 * Project     : PID-UAV-SoC
 * Description : Driver (inline) cho PID Engine qua MMIO 0x0002_0000.
 *               Thanh ghi: sw/pid_regs.h (sinh từ model/regmap.py).
 *
 * v1.0 API:
 *   pid_hw_present()            ID = PID_ID_VALUE (0x5049_4411) ?
 *   pid_hw_config(k, cfg)       8 word cấu hình kênh k: kp, ki_ts, kd_a, kd_b,
 *                               out_max, out_min, i_max, i_min
 *   pid_hw_soft_reset(mask)     I/D/Y_PREV/E_PREV <- 0, FIRST <- 1 cho các kênh trong mask
 *   pid_hw_step3(r, y, u)       một vòng 3 kênh: ghi SP/MEAS, START, chờ DONE, đọc OUT
 *   pid_hw_step1(k, r, y, &u)   một vòng 1 kênh
 * Hai hàm step trả STATUS lúc DONE (0 nếu quá hạn chờ): bit START_ERR / WERR = lỗi.
 * Chế độ mặc định: anti-windup bật, D theo phép đo (D_SRC = 1) cho mọi kênh.
 *
 * v1.1 API:
 *   pid_hw_ext_enable(spw, ff, slew)   bật SPW/FF/SLEW (đọc-sửa-ghi EXT_CTRL,
 *                                      giữ BANK = 0 và SHADOW_EN hiện tại)
 *   pid_hw_set_ff(k, ff)               ghi FF cho kênh k
 *   pid_hw_config_x(k, beta, slew_r)   bật BANK=1, ghi BETA và SLEW_R, trả BANK=0
 *   pid_hw_preset_uprev(k, u)          bật BANK=1, ghi U_PREV, trả BANK=0
 *   pid_hw_shadow(on)                  bật/tắt SHADOW_EN
 *   pid_hw_commit()                    ghi COMMIT; trả ngay (phần cứng tự chờ nếu BUSY)
 *   pid_hw_commit_pending()            đọc EXT_STATUS.PEND
 *   pid_hw_slew_flags()                đọc EXT_STATUS.SLW (3 bit, 1 mỗi kênh)
 *============================================================================*/
#ifndef PID_HW_H
#define PID_HW_H

#include <stdint.h>
#include "pid_regs.h"

#define PID_HW_MODE        (PID_CTRL_AW_EN_ALL | PID_CTRL_D_SRC_ALL)
#define PID_HW_EN(mask)    (((uint32_t)(mask) << PID_CTRL_CH_EN_SHIFT) & PID_CTRL_CH_EN)
#define PID_HW_WAIT_MAX    1000u

/* v1.0 -------------------------------------------------------------------- */

static inline int pid_hw_present(void)
{
    return PID_ID == PID_ID_VALUE;
}

static inline void pid_hw_config(uint32_t k, const int32_t cfg[8])
{
    PID_KP(k)      = cfg[0];
    PID_KI_TS(k)   = cfg[1];
    PID_KD_A(k)    = cfg[2];
    PID_KD_B(k)    = cfg[3];
    PID_OUT_MAX(k) = cfg[4];
    PID_OUT_MIN(k) = cfg[5];
    PID_I_MAX(k)   = cfg[6];
    PID_I_MIN(k)   = cfg[7];
}

static inline void pid_hw_soft_reset(uint32_t mask)
{
    PID_CTRL = PID_HW_MODE | PID_HW_EN(mask) | PID_CTRL_SOFT_RST;
}

static inline uint32_t pid_hw_wait(void)
{
    uint32_t st, n = 0;
    do {
        st = PID_STATUS;
    } while (!(st & PID_STATUS_DONE) && ++n < PID_HW_WAIT_MAX);
    return (st & PID_STATUS_DONE) ? st : 0u;
}

static inline uint32_t pid_hw_step3(const int32_t r[3], const int32_t y[3], int32_t u[3])
{
    PID_SP(0) = r[0];  PID_MEAS(0) = y[0];
    PID_SP(1) = r[1];  PID_MEAS(1) = y[1];
    PID_SP(2) = r[2];  PID_MEAS(2) = y[2];
    PID_CTRL = PID_HW_MODE | PID_HW_EN(7u) | PID_CTRL_START;
    uint32_t st = pid_hw_wait();
    u[0] = PID_OUT(0);
    u[1] = PID_OUT(1);
    u[2] = PID_OUT(2);
    return st;
}

static inline uint32_t pid_hw_step1(uint32_t k, int32_t r, int32_t y, int32_t *u)
{
    PID_SP(k)   = r;
    PID_MEAS(k) = y;
    PID_CTRL = PID_HW_MODE | PID_HW_EN(1u << k) | PID_CTRL_START;
    uint32_t st = pid_hw_wait();
    *u = PID_OUT(k);
    return st;
}

/* v1.1 -------------------------------------------------------------------- */

/* Bật/tắt SPW/FF/SLEW (3-bit mask, 1 bit mỗi kênh).
 * Đọc-sửa-ghi EXT_CTRL; giữ BANK = 0 và SHADOW_EN hiện tại. */
static inline void pid_hw_ext_enable(uint32_t spw_mask, uint32_t ff_mask, uint32_t slew_mask)
{
    uint32_t v = PID_EXT_CTRL;
    v &= ~(PID_EXT_CTRL_BANK | PID_EXT_CTRL_SPW_EN |
           PID_EXT_CTRL_FF_EN | PID_EXT_CTRL_SLEW_EN);
    v |= ((spw_mask  << PID_EXT_CTRL_SPW_EN_SHIFT)  & PID_EXT_CTRL_SPW_EN)
       | ((ff_mask   << PID_EXT_CTRL_FF_EN_SHIFT)   & PID_EXT_CTRL_FF_EN)
       | ((slew_mask << PID_EXT_CTRL_SLEW_EN_SHIFT) & PID_EXT_CTRL_SLEW_EN);
    PID_EXT_CTRL = v;
}

/* Ghi feedforward cho kênh k. */
static inline void pid_hw_set_ff(uint32_t k, int32_t ff)
{
    PID_FF(k) = ff;
}

/* Bật BANK=1, ghi BETA và SLEW_R cho kênh k, trả BANK=0. */
static inline void pid_hw_config_x(uint32_t k, int32_t beta, int32_t slew_r)
{
    uint32_t v = PID_EXT_CTRL;
    PID_EXT_CTRL  = v | PID_EXT_CTRL_BANK;
    PID_BETA(k)   = beta;
    PID_SLEW_R(k) = slew_r;
    PID_EXT_CTRL  = v & ~PID_EXT_CTRL_BANK;
}

/* Bật BANK=1, ghi U_PREV cho kênh k, trả BANK=0. */
static inline void pid_hw_preset_uprev(uint32_t k, int32_t u)
{
    uint32_t v = PID_EXT_CTRL;
    PID_EXT_CTRL  = v | PID_EXT_CTRL_BANK;
    PID_U_PREV(k) = u;
    PID_EXT_CTRL  = v & ~PID_EXT_CTRL_BANK;
}

/* Bật/tắt chế độ shadow (đọc-sửa-ghi EXT_CTRL). */
static inline void pid_hw_shadow(int on)
{
    uint32_t v = PID_EXT_CTRL;
    PID_EXT_CTRL = on ? (v | PID_EXT_CTRL_SHADOW_EN)
                      : (v & ~PID_EXT_CTRL_SHADOW_EN);
}

/* Kích COMMIT; trả ngay — phần cứng tự chờ nếu BUSY. */
static inline void pid_hw_commit(void)
{
    PID_EXT_CTRL = PID_EXT_CTRL | PID_EXT_CTRL_COMMIT;
}

/* Đọc EXT_STATUS.PEND: 1 nếu còn pending commit. */
static inline int pid_hw_commit_pending(void)
{
    return (PID_EXT_STATUS & PID_EXT_STATUS_PEND) ? 1 : 0;
}

/* Đọc EXT_STATUS.SLW: 3-bit, 1 bit mỗi kênh (SLW đã cắt output). */
static inline uint32_t pid_hw_slew_flags(void)
{
    return PID_EXT_STATUS & PID_EXT_STATUS_SLW;
}

#endif /* PID_HW_H */
