/* pid_sw_sa.c — biến thể "Q16.16 với phép nhân shift-add viết tay".
 * Dùng lại nguyên pid_sw.c, chỉ thay q_mul bằng bản không gọi __muldi3.
 * Vì là đơn vị biên dịch riêng, các hàm được đổi tên để link chung với pid_sw.c. */
#define Q16_SHIFTADD_MUL 1
#define pid_sw_init        pid_sa_init
#define pid_sw_soft_reset  pid_sa_soft_reset
#define pid_sw_step        pid_sa_step
#define pid_sw_step3       pid_sa_step3
#include "pid_sw.c"
