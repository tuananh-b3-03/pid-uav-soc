/* host_soc.h — giả lập tối thiểu soc.h để chạy bench_main.c trên máy tính (host.mk).
 * "Chu kỳ" ở đây là xung TSC của x86, KHÔNG phải chu kỳ RV32I: chỉ dùng để kiểm tra
 * logic tự kiểm (cột err) và định dạng in. */
#ifndef HOST_SOC_H
#define HOST_SOC_H
#include <stdint.h>
#include <stdio.h>
#include <x86intrin.h>

static inline uint32_t cycles(void) { return (uint32_t)__rdtsc(); }
static inline void uart_putc(char c) { putchar((int)(unsigned char)c); }
static inline void uart_puts(const char *s) { fputs(s, stdout); }
#endif
