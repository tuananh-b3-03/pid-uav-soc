# Decision log — Fixed-Point PID Flight Control Engine

> Tuần 2. Mỗi quyết định có: lựa chọn, lý do, bằng chứng (file + lệnh tái tạo). Số liệu dưới đây sinh bởi
> `python model/analyze.py` trên plant tham chiếu 3DR Iris với gain danh định (`docs/spec.md` mục 3).
> Đổi plant/gain → chạy lại và cập nhật bảng.

## D1. Rời rạc hóa (đưa nguyên vào báo cáo, Chương 3)

**Dạng PID:** parallel positional, `C(s) = Kp + Ki/s + Kd·s/(Tf·s + 1)`.

**Tích phân — backward Euler** (`s = (1 − z⁻¹)/Ts`):

```
I[n] = I[n−1] + Ki·Ts·e[n]
```

So sánh với Tustin `I[n] = I[n−1] + (Ki·Ts/2)·(e[n] + e[n−1])`:

| | Backward Euler | Tustin |
| --- | --- | --- |
| State / kênh | I | I, e[n−1] |
| Phép nhân / kênh | 1 (Ki'·e) | 1 (nếu cộng e[n]+e[n−1] trước) hoặc 2 |
| Trễ pha thêm ở 50 Hz, Ts = 1 ms | ω·Ts/2 = 9° (I chỉ chiếm phần nhỏ của C tại tần số cắt) | 0 |
| Anti-windup clamping | trực tiếp trên I | cần giữ e[n−1] nhất quán khi đóng băng |

**Chọn backward Euler**: ít state hơn (mỗi kênh tiết kiệm 1 thanh ghi), một phép nhân, logic anti-windup đơn giản.
Với Ts = 1 ms và băng thông vòng rate ≈ 10–20 Hz, khác biệt pha của khâu I là không đáng kể; bằng chứng: PID float
dùng backward Euler đã đạt mọi chỉ tiêu mục 4 của spec (Tuần 1).

**Đạo hàm có lọc** — thay `s = (1 − z⁻¹)/Ts` vào `Kd·s/(Tf·s + 1)`:

```
D[n]·(Tf + Ts) − Tf·D[n−1] = Kd·(e[n] − e[n−1])
⇒ D[n] = a_d·D[n−1] + b_d·(e[n] − e[n−1]),   a_d = Tf/(Tf + Ts),  b_d = Kd/(Tf + Ts)
```

Backward Euler cho khâu D giữ cực `z = a_d ∈ (0, 1)` với mọi `Tf > 0, Ts > 0` — luôn ổn định, không dao động
(Tustin cho cực âm khi Tf < Ts/2). Với Tf = 8 ms, Ts = 1 ms: a_d = 0.8889, tần số cắt lọc ≈ 20 Hz.

**Derivative on measurement:** thay `(e[n] − e[n−1])` bằng `−(y[n] − y[n−1])` (đúng khi r hằng giữa hai mẫu) →
`D[n] = a_d·D[n−1] − b_d·dy`. Bỏ xung `b_d·Δr` khi setpoint nhảy bậc (Tuần 3 định lượng D-kick).

## D2. Định dạng số

| Đại lượng | Định dạng | Shift khi nhân | Lý do |
| --- | --- | --- | --- |
| r, y, e, dy, P, I, D, v, u, giới hạn | Q16.16 | — | Dải ±32768 phủ ω ±2000 deg/s và u ±500 với dư; LSB 1.5e-5 nhỏ hơn LSB gyro (0.061 deg/s) ~4000 lần |
| Kp, b_d | Q16.16 | 16 | Kp 3–30, b_d 0–66 trong mọi plant đã quét (`sweep_plant.csv`) → cần phần nguyên |
| Ki·Ts, a_d | **Q1.31** | 31 | Luôn trong [0, 1); Q16.16 chỉ còn 7–11 bit có nghĩa cho Ki·Ts |

**Bằng chứng** (`results/w2_coef_quant.csv`):

| Hệ số | Giá trị | Q16.16: mã / bit / sai số tương đối | Q1.31: bit / sai số tương đối |
| --- | --- | --- | --- |
| Ki·Ts roll danh định, Ts = 1 ms | 0.0104 | 0x2AA / 9.4 bit / 6.2e-4 | 24.4 bit / 2.7e-9 |
| Ki·Ts ví dụ kế hoạch | 0.002 | 131 / 7.0 bit / 5.5e-4 | 22.0 bit / ≈0 |
| Ki·Ts roll Ki nhỏ nhất (sweep), Ts = 0.5 ms | 0.0031 | 203 / 7.7 bit / **1.9e-3** | 22.7 bit / ≈0 |
| a_d, Tf = 8 ms, Ts = 1 ms | 0.8889 | 0xE38E / 15.8 bit / 3.8e-6 | 30.8 bit / 1.2e-10 |

**Sweep định dạng × Ts** (`results/w2_format_ts.csv`, `results/plots/w2_format_ts.png`) — RMS(u_fixed − u_float) ở
chế độ replay (cùng chuỗi r, y; chỉ còn sai số số học), kịch bản Tuần 1 không nhiễu:

| Ts | Toàn Q16.16 (roll / pitch / yaw) | Q16.16 + Q1.31 (roll / pitch / yaw) |
| --- | --- | --- |
| 0.5 ms | 6.2e-3 / 7.9e-3 / 6.4e-3 | 1.8e-4 / 2.7e-4 / 5.9e-4 |
| 1 ms | 6.4e-3 / 5.8e-3 / 4.1e-3 | 1.8e-4 / 2.4e-4 / 1.9e-4 |
| 2 ms | 1.3e-3 / 1.1e-3 / 1.4e-3 | 1.2e-4 / 1.8e-4 / 1.8e-4 |

Nhận xét trung thực: với gain hiện tại, **cả hai phương án đều đạt** RMS Δu < 1 PWM với dư rất lớn. Q1.31 giảm sai số
số học 6–35 lần, và quan trọng hơn là **không suy biến khi Ki·Ts nhỏ** (Ts ngắn, Ki nhỏ, khung khác): Q16.16 rơi
xuống ~7 bit, sai số hệ số 0.2 % và tăng tỉ lệ nghịch với Ki·Ts. Chi phí phần cứng của Q1.31 là bộ dịch chọn
16/31 bit ở đầu ra bộ nhân — một mux, không thêm phép nhân. **Giữ Q1.31 cho Ki·Ts và a_d** (đã chốt).

Biến thể toàn Q16.16 chỉ tồn tại trong `pid_fixed.py` (tham số `ki_frac`, `ad_frac`) để phân tích; phần cứng
và C reference chỉ hỗ trợ Q1.31.

## D3. Làm tròn

Round-half-up ở mọi tầng: `to_q(x) = floor(x·2^k + 0.5)`, `q_mul = (a·b + 2^(sh−1)) >>> sh`. Không dùng `round()`
của Python (banker's). Truncation sẽ cho bias −0.5 LSB/phép nhân, cộng dồn trong I thành drift.

**Vùng chết tích phân** do làm tròn: `t_i = mul(Ki', e)` bằng 0 khi `|e| < 2^30 / KI_TS` mã, tức
7.5e-4 deg/s (roll), 4.4e-4 (pitch), 2.1e-4 (yaw); ca xấu nhất trong sweep (Ki nhỏ nhất, Ts = 0.5 ms) 2.5e-3 deg/s.
Tất cả nhỏ hơn 1 LSB gyro (0.061 deg/s) 25–285 lần → không gây sai lệch xác lập.

Bằng chứng `>>` của Python ≡ `>>>` của Verilog trên số âm: `test_python_shift_equals_verilog_ashr`
(mô phỏng arithmetic shift trên word 64-bit two's complement, 2000 giá trị ngẫu nhiên + biên).

## D4. Thứ tự phép toán (bất biến — FSM Tuần 4 phải theo)

```
a. e = r − y;            dy = y − y_prev  (FIRST: dy = 0)
b. P = mul(Kp, e, 16);   t_i = mul(Ki', e, 31);   t_da = mul(a_d, D_prev, 31);   t_db = mul(b_d, dy, 16)
c. D = t_da − t_db;      I_c = I_prev + t_i;      pd = P + D;                    v = pd + I_c
d. freeze = AW_EN ∧ ((v > U_max ∧ e > 0) ∨ (v < U_min ∧ e < 0))
   I_new = freeze ? I_prev : clamp(I_c, I_min, I_max);   u = clamp(pd + I_new, U_min, U_max)
```

Cộng bão hòa không có tính kết hợp, nên `(P + D) + I ≠ P + (D + I)` khi có tràn. `pd` tính một lần và dùng lại cho
cả `v` và `u`. Bằng chứng tuân thủ: `test_trace_matches_independent_spec` viết lại a–d độc lập và so 5000 bước
ngẫu nhiên (5 % cực trị ép tràn), cả hai chế độ D_SRC.

## D5. Chính sách tràn: bão hòa, cờ OVF chỉ để báo

**Range analysis** (`results/w2_range.csv`): ω bắt đầu −2000 deg/s, r = +2000 rồi −2000 tại 0.6 s, u bão hòa, có nhiễu
gyro và nhiễu tải.

| Trục | Gain | max\|e\| | Kp·4000 | max\|D\| | max\|I_c\| | Bước có OVF | max \|Δu\| replay |
| --- | --- | --- | --- | --- | --- | --- | --- |
| roll | danh định | 4000 | 20 800 | 629 | 43 | 0 | 1.1e-3 |
| roll | max sweep | 4000 | 45 730 | 1843 | 101 | 339 (P) | 1.1e-3 |
| pitch | danh định | 4000 | 35 200 | 664 | 70 | 82 (P) | 6e-4 |
| pitch | max sweep | 4000 | 59 357 | 1516 | 119 | 544 (P) | 6e-4 |
| yaw | danh định | 4000 | 73 200 | 348 | 146 | 600 (P) | 5e-4 |
| yaw | max sweep | 4000 | 119 656 | 771 | 374 | 600 (P) | 8e-4 |

Kết luận:
- Trong vận hành bình thường (kịch bản Tuần 1, 81 plant của sweep): |P| ≤ 897, không có tràn, dư ≈ 37 lần.
- Trong ca xấu nhất về lý thuyết (|e| = 4000), **P tràn** với pitch/yaw ngay cả gain danh định (Kp·|e| > 32768
  khi |e| > 32768/Kp = 3724 / 1791 deg/s). Không mở rộng định dạng vì tràn này **vô hại**: P bão hòa về ±32768 đúng
  chiều, và `u` vẫn đúng miễn là `32768 − |D| − I_max > U_max` (ở đây 32768 − 1843 − 250 ≫ 500). Bằng chứng: Δu replay
  trong ca này vẫn ≤ 1.1e-3 PWM, và `test_p_overflow_is_transparent_when_u_saturates` (u fixed = u float).
- Do đó: mọi phép toán bão hòa (không wrap), cờ OVF ghi vào STATUS.OVF như thông tin chẩn đoán, không chặn tính.
  Ràng buộc cấu hình cần ghi vào spec Tuần 4: `|D|max + I_max + U_max < 32768`.
- Luật phát hiện tràn của RTL (bit [63:47] của P64 + 2^15 với sh = 16, bit [63:62] với sh = 31) trùng hoàn toàn cờ
  của `q_mul`: `test_overflow_bit_rule_matches_q_mul` (40 000 cặp ngẫu nhiên + 169 cặp biên mỗi shift).

## D6. Biên lượng tử hóa vào/ra

CPU ghi SP và MEAS dạng Q16.16 (`to_q`), đọc OUT dạng Q16.16. Golden Model chỉ nhận/trả số nguyên; lớp bọc
`PidFixed` làm phép chuyển đổi ở đúng biên MMIO này. Chuyển raw gyro (16.4 LSB per deg/s) sang Q16.16 và OUT sang
PWM nguyên là việc của firmware (Tuần 9–10), ngoài Golden Model.

## D7. Kết quả float vs fixed (tiêu chí xong Tuần 2)

`results/w2_float_vs_fixed.csv`, `results/plots/w2_float_vs_fixed.png` — Ts = 1 ms, Q16.16/Q1.31, kịch bản Tuần 1:

| Trục | RMS Δu vòng kín | max Δu vòng kín | max Δu replay | max Δω | Sai lệch xác lập float / fixed (3 s) | p2p ω giữ setpoint float / fixed |
| --- | --- | --- | --- | --- | --- | --- |
| roll | 0.074 | 0.86 | 2.5e-4 | 0.005 deg/s | −0.0284 / −0.0285 deg/s | 0.031 / 0.035 deg/s |
| pitch | 0.160 | 1.45 | 5.7e-4 | 0.005 deg/s | −0.0282 / −0.0288 deg/s | 0.021 / 0.017 deg/s |
| yaw | 0.0002 | 0.0007 | 7.1e-4 | 0.0002 deg/s | −0.0296 / −0.0296 deg/s | 0.003 / 0.004 deg/s |

- **RMS Δu < 1 PWM**: đạt cả 3 trục (có và không có nhiễu).
- Các gai Δu vòng kín (0.86 roll, 1.45 pitch) **không phải sai số số học**: chúng bằng đúng `(Kp + b_d) × 1 LSB gyro`
  = 0.85 / 1.42 PWM. Hai vòng chạy plant riêng; khi ω lệch nhau 0.005 deg/s và nằm sát ngưỡng làm tròn của gyro,
  một bên đọc lệch 1 count. Replay (cùng y) cho sai số thuần số học chỉ ≤ 7e-4 PWM.
- **Không limit cycle**: khi giữ setpoint 3 s không nhiễu, dao động đỉnh-đỉnh của ω với fixed bằng float (≤ 0.035
  deg/s, dưới 1 LSB gyro) — dao động nhỏ còn lại do lượng tử của gyro, có ở cả hai.
- Bộ điều khiển fixed vẫn đạt mọi chỉ tiêu mục 4 spec (`test_week2_done_criterion_rms_du`).
- **Không tràn** trong kịch bản vận hành; ca xấu nhất xem D5.

## D8. Golden Model v0.9 — phạm vi và việc còn lại

`model/pid_fixed.py` đã có: thứ tự a–d, clamping anti-windup (AW_EN), FIRST, preset I (bumpless), CFG_ERR,
D_SRC (dy = e_prev − e khi D trên error — một datapath, chỉ mux nguồn dy), cờ SAT / AWF / OVF, trace đủ 12 thanh
ghi làm việc. Chuỗi (r, y) vòng kín ghi ở `results/w2_closed_loop_fixed.csv` cho S13 của Tuần 3.

Tuần 3 → v1.0: so sánh các phương án anti-windup, định lượng D-kick, gen_vectors.py, C reference khớp bit.
Ghi chú cho register map Tuần 4: D_SRC = 0 cần thêm thanh ghi e_prev mỗi kênh (ví dụ +0x3C).
