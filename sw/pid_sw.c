/* pid_sw.c — C reference, đúng thứ tự phép toán của Golden Model v1.1.
 * Biên dịch được cho cả host (gcc x86) và RV32I bare-metal (cần -lgcc cho __muldi3). */
#include "pid_sw.h"

void pid_sw_init(pid_sw_t *c)
{
    c->i_state = c->d_state = c->y_prev = c->e_prev = 0;
    c->p_dbg   = 0;
    c->flags   = 0;
    c->first   = 1;
    /* v1.1 */
    c->u_prev  = 0;
    c->beta    = Q16_ONE;
    c->spw_en  = 0;
    c->ff_en   = 0;
    c->slew_en = 0;
    c->ff      = 0;
    c->slew_r  = 0;
}

void pid_sw_soft_reset(pid_sw_t *c)
{
    c->i_state = 0;
    c->d_state = 0;
    c->first   = 1;
    c->u_prev  = 0;  /* v1.1 */
}

q16_t pid_sw_step(pid_sw_t *c, q16_t r, q16_t y)
{
    uint8_t ovf = 0;
    q16_t dx = 0, d_prev = 0;

    /* a. sai lệch và vi phân */
    q16_t e = q_sub(r, y, &ovf);
    if (!c->first) {
        dx     = c->d_src ? q_sub(y, c->y_prev, &ovf) : q_sub(c->e_prev, e, &ovf);
        d_prev = c->d_state;
    }

    /* a'. SPW: setpoint weighting */
    q16_t e_p;
    if (c->spw_en) {
        q16_t rw = q_mul(c->beta, r, 16, &ovf);
        e_p = q_sub(rw, y, &ovf);
    } else {
        e_p = e;
    }

    /* b. bốn phép nhân (P dùng e_p; I, D dùng e / dy) */
    q16_t p    = q_mul(c->kp,    e_p,    16, &ovf);
    q16_t t_i  = q_mul(c->ki_ts, e,      31, &ovf);
    q16_t t_da = q_mul(c->kd_a,  d_prev, 31, &ovf);
    q16_t t_db = q_mul(c->kd_b,  dx,     16, &ovf);

    /* c. cộng/trừ */
    q16_t d   = q_sub(t_da, t_db, &ovf);
    q16_t i_c = q_add(c->i_state, t_i, &ovf);
    q16_t pd  = q_add(p, d, &ovf);

    /* c'. FF: feedforward */
    q16_t pdf = c->ff_en ? q_add(pd, c->ff, &ovf) : pd;

    q16_t v = q_add(pdf, i_c, &ovf);

    /* d. anti-windup và giới hạn đầu ra */
    uint8_t freeze = c->aw_en && ((v > c->out_max && e > 0) || (v < c->out_min && e < 0));
    q16_t i_new = freeze ? c->i_state : q_clamp(i_c, c->i_min, c->i_max);
    q16_t u_sum = q_add(pdf, i_new, &ovf);
    q16_t u_c   = q_clamp(u_sum, c->out_min, c->out_max);

    /* d'. SLEW: giới hạn tốc độ đầu ra (bỏ qua ở lần FIRST) */
    q16_t u;
    if (c->slew_en && !c->first) {
        q16_t s_lo = q_sub(c->u_prev, c->slew_r, &ovf);
        q16_t s_hi = q_add(c->u_prev, c->slew_r, &ovf);
        u = q_clamp(u_c, s_lo, s_hi);
    } else {
        u = u_c;
    }

    /* flags: bit0 SAT, bit1 AWF, bit2 OVF, bit3 SLW */
    uint8_t fl = 0;
    if (u_c != u_sum) fl |= PID_FLAG_SAT;
    if (freeze)       fl |= PID_FLAG_AWF;
    if (ovf)          fl |= PID_FLAG_OVF;
    if (u != u_c)     fl |= PID_FLAG_SLW;

    /* WB */
    c->i_state = i_new;
    c->d_state = d;
    c->y_prev  = y;
    c->e_prev  = e;
    c->first   = 0;
    c->p_dbg   = p;
    c->u_prev  = u;
    c->flags   = fl;
    return u;
}

void pid_sw_step3(pid_sw_t c[3], const q16_t r[3], const q16_t y[3], q16_t u[3])
{
    u[0] = pid_sw_step(&c[0], r[0], y[0]);
    u[1] = pid_sw_step(&c[1], r[1], y[1]);
    u[2] = pid_sw_step(&c[2], r[2], y[2]);
}
