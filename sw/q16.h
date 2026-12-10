/* q16.h — số học Q16.16 / Q1.31 bit-exact với model/fixed.py (Golden Model v1.0).
 *
 * Quy tắc:
 *  - Không bao giờ để int32 tràn (undefined behavior): tính trong int64 rồi bão hòa.
 *  - >> trên int64 âm: GCC định nghĩa là dịch số học (xem GCC manual,
 *    "Integers implementation"), trùng với >> (floor) của Python và >>> của Verilog.
 *  - Làm tròn round-half-up: cộng 2^(sh-1) trước khi dịch.
 *  - Mỗi hàm OR cờ tràn vào *ovf (có thể truyền NULL qua macro Q_NOOVF).
 */
#ifndef Q16_H
#define Q16_H
#include <stdint.h>

typedef int32_t q16_t;

#define Q16_ONE      ((q16_t)0x00010000)
#define Q_INT32_MAX  ((int32_t)0x7FFFFFFF)
#define Q_INT32_MIN  ((int32_t)(-0x7FFFFFFF - 1))

/* Hằng số thời gian biên dịch: Q16(1.5) -> 0x00018000. Chỉ dùng cho hằng số. */
#define Q16(x)  ((q16_t)((x) * 65536.0 + ((x) >= 0 ? 0.5 : -0.5)))

static inline int32_t sat32_i64(int64_t x, uint8_t *ovf)
{
    if (x > Q_INT32_MAX) { *ovf |= 1u; return Q_INT32_MAX; }
    if (x < Q_INT32_MIN) { *ovf |= 1u; return Q_INT32_MIN; }
    return (int32_t)x;
}

/* Nhân 32x32 -> 64 có dấu không dùng phép nhân của CPU/libgcc: shift-add trên trị
 * tuyệt đối, lặp theo số bit của toán hạng nhỏ hơn (thời gian phụ thuộc dữ liệu).
 * |a|·|b| <= 2^62 nên luôn vừa int64. */
static inline int64_t mul32x32_shiftadd(int32_t a, int32_t b)
{
    uint32_t ua = (a < 0) ? (uint32_t)0 - (uint32_t)a : (uint32_t)a;
    uint32_t ub = (b < 0) ? (uint32_t)0 - (uint32_t)b : (uint32_t)b;
    int neg = (a < 0) != (b < 0);
    if (ub > ua) { uint32_t t = ua; ua = ub; ub = t; }   /* lặp trên toán hạng nhỏ */
    uint64_t x = ua, acc = 0;
    while (ub) {
        if (ub & 1u) acc += x;
        x <<= 1;
        ub >>= 1;
    }
    return neg ? -(int64_t)acc : (int64_t)acc;
}

/* sh = 16 (Q16.16 x Q16.16) hoặc 31 (Q1.31 x Q16.16) */
static inline q16_t q_mul(q16_t a, q16_t b, int sh, uint8_t *ovf)
{
#ifdef Q16_SHIFTADD_MUL
    int64_t p = mul32x32_shiftadd(a, b) + ((int64_t)1 << (sh - 1));
#else
    int64_t p = (int64_t)a * (int64_t)b + ((int64_t)1 << (sh - 1));   /* -> __muldi3 */
#endif
    return sat32_i64(p >> sh, ovf);
}

static inline q16_t q_add(q16_t a, q16_t b, uint8_t *ovf)
{
    return sat32_i64((int64_t)a + (int64_t)b, ovf);
}

static inline q16_t q_sub(q16_t a, q16_t b, uint8_t *ovf)
{
    return sat32_i64((int64_t)a - (int64_t)b, ovf);
}

static inline q16_t q_clamp(q16_t v, q16_t lo, q16_t hi)
{
    return (v < lo) ? lo : (v > hi) ? hi : v;
}

#endif /* Q16_H */
