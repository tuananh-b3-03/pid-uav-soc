/*==============================================================================
 * File        : pid_hw.h
 * Project     : PID-UAV-SoC
 * Description : Driver (inline) cho PID Engine qua MMIO 0x0002_0000 (Tuần 8).
 *               Thanh ghi: sw/pid_regs.h (sinh từ model/regmap.py).
 *
 *   pid_hw_present()            ID = 0x5049_4410 ?
 *   pid_hw_config(k, cfg)       8 word cấu hình kênh k: kp, ki_ts, kd_a, kd_b,
 *                               out_max, out_min, i_max, i_min (thứ tự bench_vectors.h)
 *   pid_hw_soft_reset(mask)     I/D/Y_PREV/E_PREV <- 0, FIRST <- 1 cho các kênh trong mask
 *   pid_hw_step3(r, y, u)       một vòng 3 kênh: ghi SP/MEAS, START, chờ DONE, đọc OUT
 *   pid_hw_step1(k, r, y, &u)   một vòng 1 kênh
 * Hai hàm step trả STATUS lúc DONE (0 nếu quá hạn chờ): bit START_ERR / WERR = lỗi.
 * Chế độ mặc định: anti-windup bật, D theo phép đo (D_SRC = 1) cho mọi kênh.
 *============================================================================*/
#ifndef PID_HW_H
#define PID_HW_H

#include <stdint.h>
#include "pid_regs.h"

#define PID_HW_MODE        (PID_CTRL_AW_EN_ALL | PID_CTRL_D_SRC_ALL)
#define PID_HW_EN(mask)    (((uint32_t)(mask) << PID_CTRL_CH_EN_SHIFT) & PID_CTRL_CH_EN)
#define PID_HW_WAIT_MAX    1000u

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
    PID_SP(k) = r;
    PID_MEAS(k) = y;
    PID_CTRL = PID_HW_MODE | PID_HW_EN(1u << k) | PID_CTRL_START;
    uint32_t st = pid_hw_wait();
    *u = PID_OUT(k);
    return st;
}

#endif /* PID_HW_H */
