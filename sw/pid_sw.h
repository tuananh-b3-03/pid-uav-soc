/* pid_sw.h — PID phần mềm, bit-exact với Golden Model v1.1 (model/pid_fixed.py). */
#ifndef PID_SW_H
#define PID_SW_H
#include <stdint.h>
#include "q16.h"

#define PID_FLAG_SAT      0x1u
#define PID_FLAG_AWF      0x2u
#define PID_FLAG_OVF      0x4u
#define PID_FLAG_SLW      0x8u   /* v1.1: slew limiter đã cắt u */

typedef struct {
    /* cấu hình (tương ứng thanh ghi) */
    q16_t kp;               /* Q16.16 */
    q16_t ki_ts;            /* Q1.31  Ki·Ts */
    q16_t kd_a;             /* Q1.31  a_d = Tf/(Tf+Ts) */
    q16_t kd_b;             /* Q16.16 b_d = Kd/(Tf+Ts) */
    q16_t out_max, out_min;
    q16_t i_max, i_min;
    uint8_t aw_en;          /* 1: conditional integration */
    uint8_t d_src;          /* 1: đạo hàm trên measurement, 0: trên error */
    /* trạng thái */
    q16_t i_state, d_state, y_prev, e_prev;
    uint8_t first;
    /* kết quả của lần tính gần nhất (debug, tương ứng P_DBG / STATUS) */
    q16_t p_dbg;
    uint8_t flags;          /* bit0 SAT, bit1 AWF, bit2 OVF, bit3 SLW */
    /* v1.1: cấu hình mở rộng */
    uint8_t spw_en;         /* setpoint weighting */
    uint8_t ff_en;          /* feedforward */
    uint8_t slew_en;        /* slew rate limiter */
    q16_t beta;             /* Q16.16, default Q16_ONE (1.0) */
    q16_t ff;               /* Q16.16 feedforward value */
    q16_t slew_r;           /* Q16.16 slew rate limit (>= 0) */
    q16_t u_prev;           /* previous output for slew */
} pid_sw_t;

void  pid_sw_init(pid_sw_t *c);                       /* xóa trạng thái, FIRST = 1 */
void  pid_sw_soft_reset(pid_sw_t *c);                 /* I = D = 0, FIRST = 1 */
q16_t pid_sw_step(pid_sw_t *c, q16_t r, q16_t y);
void  pid_sw_step3(pid_sw_t c[3], const q16_t r[3], const q16_t y[3], q16_t u[3]);

#endif
