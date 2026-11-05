/* pid_float.c — biến thể float (soft-float trên RV32I: __mulsf3, __addsf3, __subsf3,
 * __gtsf2, __ltsf2...). Cùng cấu trúc phương trình và anti-windup clamping như
 * Golden Model, D trên measurement. Chỉ dùng để đo chu kỳ, không yêu cầu bit-exact. */
#include "pid_float.h"

void pidf_init(pidf_t *c, float kp, float ki_ts, float kd_a, float kd_b,
               float u_lim, float i_lim)
{
    c->kp = kp; c->ki_ts = ki_ts; c->kd_a = kd_a; c->kd_b = kd_b;
    c->out_max = u_lim; c->out_min = -u_lim; c->i_max = i_lim; c->i_min = -i_lim;
    c->i = c->d = c->y_prev = 0.0f;
    c->first = 1;
}

static inline float clampf(float v, float lo, float hi)
{
    return (v < lo) ? lo : (v > hi) ? hi : v;
}

float pidf_step(pidf_t *c, float r, float y)
{
    float e = r - y;
    float dx = c->first ? 0.0f : (y - c->y_prev);
    float d_prev = c->first ? 0.0f : c->d;
    float p = c->kp * e;
    float d = c->kd_a * d_prev - c->kd_b * dx;
    float i_c = c->i + c->ki_ts * e;
    float pd = p + d;
    float v = pd + i_c;
    int freeze = (v > c->out_max && e > 0.0f) || (v < c->out_min && e < 0.0f);
    float i_new = freeze ? c->i : clampf(i_c, c->i_min, c->i_max);
    float u = clampf(pd + i_new, c->out_min, c->out_max);
    c->i = i_new; c->d = d; c->y_prev = y; c->first = 0;
    return u;
}

void pidf_step3(pidf_t c[3], const float r[3], const float y[3], float u[3])
{
    u[0] = pidf_step(&c[0], r[0], y[0]);
    u[1] = pidf_step(&c[1], r[1], y[1]);
    u[2] = pidf_step(&c[2], r[2], y[2]);
}
