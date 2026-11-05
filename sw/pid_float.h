#ifndef PID_FLOAT_H
#define PID_FLOAT_H
#include <stdint.h>

typedef struct {
    float kp, ki_ts, kd_a, kd_b, out_max, out_min, i_max, i_min;
    float i, d, y_prev;
    uint8_t first;
} pidf_t;

void  pidf_init(pidf_t *c, float kp, float ki_ts, float kd_a, float kd_b,
                float u_lim, float i_lim);
float pidf_step(pidf_t *c, float r, float y);
void  pidf_step3(pidf_t c[3], const float r[3], const float y[3], float u[3]);

#endif
