/* pid_sw.c — C reference, đúng thứ tự phép toán của Golden Model v1.0.
 * Biên dịch được cho cả host (gcc x86) và RV32I bare-metal (cần -lgcc cho __muldi3). */
#include "pid_sw.h"

void pid_sw_init(pid_sw_t *c)
{
    c->i_state = c->d_state = c->y_prev = c->e_prev = 0;
    c->p_dbg = 0;
    c->flags = 0;
    c->first = 1;
}

void pid_sw_soft_reset(pid_sw_t *c)
{
    c->i_state = 0;
    c->d_state = 0;
    c->first = 1;
}

q16_t pid_sw_step(pid_sw_t *c, q16_t r, q16_t y)
{
    uint8_t ovf = 0;
    q16_t e, dx, d_prev;

    /* 1 */
    e = q_sub(r, y, &ovf);
    if (c->first) {
        dx = 0;
        d_prev = 0;
    } else {
        dx = c->d_src ? q_sub(y, c->y_prev, &ovf) : q_sub(c->e_prev, e, &ovf);
        d_prev = c->d_state;
    }
    /* 2 */
    q16_t p    = q_mul(c->kp,    e,      16, &ovf);
    q16_t t_i  = q_mul(c->ki_ts, e,      31, &ovf);
    q16_t t_da = q_mul(c->kd_a,  d_prev, 31, &ovf);
    q16_t t_db = q_mul(c->kd_b,  dx,     16, &ovf);
    /* 3 */
    q16_t d   = q_sub(t_da, t_db, &ovf);
    q16_t i_c = q_add(c->i_state, t_i, &ovf);
    q16_t pd  = q_add(p, d, &ovf);
    q16_t v   = q_add(pd, i_c, &ovf);
    /* 4 */
    uint8_t freeze = c->aw_en && ((v > c->out_max && e > 0) || (v < c->out_min && e < 0));
    q16_t i_new = freeze ? c->i_state : q_clamp(i_c, c->i_min, c->i_max);
    q16_t u_pre = q_add(pd, i_new, &ovf);
    q16_t u     = q_clamp(u_pre, c->out_min, c->out_max);

    uint8_t fl = 0;
    if (u != u_pre)  fl |= PID_FLAG_SAT;
    if (freeze)      fl |= PID_FLAG_AWF;
    if (ovf)         fl |= PID_FLAG_OVF;
    if (c->out_min > c->out_max || c->i_min > c->i_max) fl |= PID_FLAG_CFG_ERR;

    /* WB */
    c->i_state = i_new;
    c->d_state = d;
    c->y_prev  = y;
    c->e_prev  = e;
    c->first   = 0;
    c->p_dbg   = p;
    c->flags   = fl;
    return u;
}

void pid_sw_step3(pid_sw_t c[3], const q16_t r[3], const q16_t y[3], q16_t u[3])
{
    u[0] = pid_sw_step(&c[0], r[0], y[0]);
    u[1] = pid_sw_step(&c[1], r[1], y[1]);
    u[2] = pid_sw_step(&c[2], r[2], y[2]);
}
