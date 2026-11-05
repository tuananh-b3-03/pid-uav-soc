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

Tuần 3 → v1.0: **đã xong**, xem D9–D13 (anti-windup, D-kick, vector, C reference, SW baseline).
Ghi chú cho register map Tuần 4: D_SRC = 0 cần thêm thanh ghi e_prev mỗi kênh (ví dụ +0x3C).

## D9. Anti-windup: chọn clamping (conditional integration) cho phần cứng

**Kịch bản** (`python model/w3_antiwindup.py` → `results/w3_antiwindup.csv`, `results/plots/w3_antiwindup.png`):
roll, plant Iris, không nhiễu gyro. Tại 0.05 s setpoint nhảy 0 → +100 deg/s đồng thời có mô-men nhiễu
ngược chiều bằng 120 % mô-men tối đa của actuator (k_u·500) trong 0.6 s, nên u bão hòa +500; sau đó nhiễu
giảm còn 30 %. Metric tính từ lúc nhiễu giảm.

| Phương pháp | Thoát bão hòa | Overshoot | Vào ±2 % | Δω fixed vs float |
| --- | --- | --- | --- | --- |
| Không anti-windup (I kẹp ±30000) | 385 ms | 966 % | chưa vào sau 1.85 s | 0.009 deg/s |
| Chỉ giới hạn I (±250) | 202 ms | 17.3 % | 1361 ms | 0.005 deg/s |
| **Clamping (HW)** | 193 ms | **0 %** | 1353 ms | 0.005 deg/s |
| Back-calculation, Kb = Ts/√(Ti·Td) | 185 ms | 0 % | chưa vào sau 1.85 s | — (chỉ float) |

**Chọn clamping**: không cần phép nhân thứ 5 (back-calculation cần `Kb·(u − v)` → bộ nhân chia sẻ phải
làm 5 phép nhân/kênh), overshoot 0 %, và bản fixed-point bám float trong 0.005 deg/s. Back-calculation thoát bão
hòa nhanh nhất nhưng tiến về setpoint từ phía dưới và rất chậm với Kb này; không tune thêm vì không đưa vào HW —
chỉ trình bày trong báo cáo như phương án so sánh. Giới hạn I đơn thuần đã chặn phần lớn windup nhưng còn
overshoot 17 %.

## D10. Derivative kick: D trên measurement

`results/w3_dkick.csv`, `results/plots/w3_dkick.png`. Setpoint nhảy bậc Δr (biên độ bước của spec mục 4),
y chưa đổi. Với D trên error, D = b_d·Δr đúng bằng công thức giải tích:

| Trục | Δr | D trên error | u chưa kẹp (error) | u (measurement) |
| --- | --- | --- | --- | --- |
| roll | 50 | 433.3 | 693.3 → kẹp 500 | 260.5, không bão hòa |
| pitch | 50 | 722.2 | 1162.2 → kẹp 500 | 440.9, không bão hòa |
| yaw | 30 | 900.0 | 1449.0 → kẹp 500 | 549.0 → kẹp 500 (do **P**: Kp·Δr = 549 > U_max) |

D trên error đẩy u vượt U_max ở cả ba trục, trong khi D trên measurement giữ D = 0 tại mẫu nhảy. Riêng yaw
vẫn bão hòa ở bước 30 deg/s vì Kp·Δr tự nó đã lớn hơn 500 — đó là tính chất của gain, không phải của D-kick;
ghi rõ trong báo cáo để không đổ cho D. **Giữ D_SRC = 1 làm mặc định**, D_SRC = 0 chỉ để trình diễn (E3).

## D11. Ngữ nghĩa chốt cho Golden v1.0

1. `SOFT_RST` đặt I = D = 0 và FIRST = 1. Ghi `I_STATE` (preset, bumpless) **chỉ đổi I**, không xóa D hay
   FIRST. Vector `PRESET_I` theo đúng nghĩa này; `PidFixedChannel.reset(i0)` = SOFT_RST rồi preset.
2. `FIRST`: dy = 0 và D_prev dùng 0 ở lần tính đầu; I không bị ảnh hưởng (để preset hoạt động).
3. `CFG_ERR` (min > max): Golden từ chối cấu hình, phần cứng báo CFG_ERR và không tính → không có kỳ vọng số học
   nên **không có vector CFG_ERR**; kiểm bằng `tb_pid_mmio` (F6). C reference vẫn tính và bật bit 3 của
   FLAGS nếu bị cấu hình sai (chỉ để debug trên firmware), không nằm trong vector.
4. `AW_EN = 0` vẫn kẹp I trong [I_MIN, I_MAX]. "Không anti-windup" = AW_EN 0 và giới hạn I rất rộng.
5. D_SRC = 0 cần thanh ghi `E_PREV` (RO) mỗi kênh, đề xuất offset +0x3C (ô cuối còn trống) → cập nhật regmap
   Tuần 4 (khớp ghi chú ở D8).

## D12. Test vector (`model/gen_vectors.py` → `tb/vectors/`)

12 571 bước, tất định (seed 20261105). Định dạng: xem docstring đầu `gen_vectors.py` (cfg 10 word, in 2 word,
exp 5 word / bước: OUT, I_STATE, D_STATE, P_DBG, FLAGS). Phân bố:

| Nhóm | Bước | Nội dung |
| --- | --- | --- |
| directed `d_*` | 171 | error = 0, ±max, Kp = 0 / Ki' = 0 / mọi hệ số = 0, tràn 0x8000_0000², u chạm U_max / U_min, freeze hai chiều, I chạm I_max / I_min, D_SRC 0/1, preset, tie làm tròn ±0x8000 |
| random `rand` | 9 457 | hệ số và input ngẫu nhiên trong miền hợp lệ (5 % input cực trị) |
| random `rand_wild` | 543 | hệ số int32 ngẫu nhiên, ép tràn |
| closed-loop `cl_*` | 2 400 | (r, y) từ `results/w2_closed_loop_fixed.csv`; Golden tái tạo đúng cột `u` của file đó |

Độ phủ nhánh (từ `vec_trace.csv`): freeze e > 0 / e < 0 = 3 174 / 3 208; I bị kẹp trên / dưới = 533 / 593;
u bão hòa 9 793; có OVF 7 237; bước FIRST 356 — vplan F4 yêu cầu ≥ 10 lần mỗi nhánh.
`test_w3_vectors.py` phát lại toàn bộ vector qua Golden: sửa Golden mà quên sinh lại vector thì test fail.

## D13. C reference (`sw/q16.h`, `sw/pid_sw.c`) và đo SW baseline

- Không để int32 tràn (UB): mọi phép tính trong int64 rồi bão hòa; `>>` trên int64 âm là dịch số học (GCC định
  nghĩa), có kiểm bằng vector, ghi vào báo cáo.
- `make -C sw -f host.mk test`: 12 571 vector, **0 mismatch** ở -O0 / -O2 / -O3 / -Os, sạch UBSan; biến thể nhân
  shift-add cũng 0 mismatch. Phép thử đột biến: bỏ bước cộng 2^(sh−1) trong `q_mul` → 20 825 mismatch, tức bộ vector
  đủ nhạy để bắt lỗi làm tròn.
- SW baseline trên RV32I **đã đo**, xem bên dưới; số "chu kỳ" của `make -f host.mk bench` là TSC x86, chỉ để kiểm logic.

**D13 (bổ sung). SW baseline đo trên RV32I (ModelSim, 2026-11-05)**

Firmware `sw/bench_main.c`, 3 biến thể: Q16.16 `__muldi3`, Q16.16 shift-add, float soft-float, chạy 64 bước vòng kín
trên lõi RV32I qua `tb_soc +firmware`, bộ nhớ lý tưởng. Chi phí đo đã trừ (`overhead_pair` = 1, `overhead_mul_frame` = 6).
`selfcheck_err` = 0 ở mọi dòng Q16.16: u của lõi RV32I khớp Golden từng bit trên 64 bước.

| Phép đo | min | mean | max (chu kỳ) | max @ 50 MHz | tải CPU @ 1 kHz |
| --- | --- | --- | --- | --- | --- |
| Nhân Q16.16, `__muldi3` | 52 | 260 | 780 | | |
| Nhân Q16.16, shift-add | 11 | 168 | 384 | | |
| PID 1 kênh, int64 | 431 | 1620 | 3366 | 67.3 µs | |
| PID 3 kênh, int64 | 1326 | 4881 | 10131 | 202.6 µs | 20.3 % |
| PID 1 kênh, shift-add | 235 | 1084 | 1889 | 37.8 µs | |
| PID 3 kênh, shift-add | 738 | 3316 | 5719 | 114.4 µs | 11.4 % |
| PID 1 kênh, soft-float | 868 | 2463 | 3272 | 65.4 µs | |
| PID 3 kênh, soft-float | 2637 | 7276 | 9668 | 193.4 µs | 19.3 % |

- Thời gian phụ thuộc dữ liệu (max gấp 2-3 lần min) vì `__muldi3` lặp theo số bit của toán hạng và nhánh bão hòa.
- Soft-float: build có float vượt IMEM 16 KB 5 960 byte, nên đo bằng IMEM 32 KB **chỉ trong mô phỏng**
  (`make bench32k`, `soc_top` IMEM_AW = 13, code 22 344 byte). Các dòng int64/shift-add của lần chạy này trùng
  từng chu kỳ với lần chạy 16 KB (bộ nhớ lý tưởng). Float không tự kiểm với Golden (khác định dạng số), cột
  `selfcheck_err` để trống.
- Giả định F_CLK = 50 MHz; đo lại trên board ở Tuần 9 với cùng firmware. Đây là mốc để so với bộ gia tốc PID phần cứng.

## D14. Register map (Tuần 4, `model/regmap.py` → `docs/regmap.md`, `sw/pid_regs.h`, `rtl/pid/pid_regs.vh`)

Khối chung 0x00–0x3F (CTRL, STATUS, CYCLE_LAST, ID), mỗi kênh 16 word ở `0x40·(k+1)`: 8 cấu hình, SP, MEAS, OUT,
I_STATE, D_STATE, Y_PREV, P_DBG, E_PREV (+0x3C, đúng ghi chú D8/D11). Bố cục gợi ý cũ trong `soc_top.v`
(kênh 0x10/0x40/0x70, 12 word) không đủ chỗ cho 16 thanh ghi/kênh nên bỏ. AW_EN, D_SRC, CH_EN là bit riêng từng kênh
trong CTRL; FIRST/SAT/AWF/OVF/CFG_ERR là bit riêng từng kênh trong STATUS (cùng thứ tự bit với FLAGS của vector).
Một file Python sinh mọi header, nên firmware, RTL và tài liệu không thể lệch nhau.

## D15. Ngữ nghĩa MMIO: không stall CPU, ghi khi BUSY bị bỏ

- `ready` luôn = 1, `rdata` registered (giống DMEM): slave PID không bao giờ dừng pipeline lõi.
- Ghi bất kỳ thanh ghi nào khi `BUSY` = 1 bị bỏ và bật `STATUS.WERR` (dính, W1C). Nhờ vậy datapath đọc thẳng SP,
  MEAS, cấu hình từ register file trong lúc tính, không cần chốt đầu vào (tiết kiệm 3 × 10 × 32 flip-flop).
  Phương án bị loại: hạ `ready` để stall lệnh ghi tới khi xong. Đơn giản cho firmware nhưng khóa CPU tới 36 chu
  kỳ, đi ngược mục tiêu giải phóng CPU.
- START có kênh bật bị CFG_ERR: từ chối cả lần (không tính kênh nào), `DONE` + `START_ERR`. Tính một phần sẽ để
  state các kênh lệch pha nhau, khó debug hơn.
- SOFT_RST và START cùng một lần ghi: reset trước, tính sau. Ghi I_STATE = preset, chỉ đổi I (D11.1).
- Bằng chứng: 13 test MMIO trong `model/test_pid_arch.py`, cũng là kịch bản cho `tb_pid_mmio` (vplan F6).

## D16. Datapath và lịch: 1 MUL pipeline 2 tầng, 1 ALU, 1 CMP, tuần tự từng kênh

`python model/pid_arch.py`. Lịch sinh tự động bằng list scheduling trên đồ thị phụ thuộc của thứ tự a–d với ràng
buộc tài nguyên; bộ thực thi chu kỳ báo lỗi nếu op đọc kết quả chưa sẵn sàng hoặc vượt số khối.

| Kết quả | Giá trị |
| --- | --- |
| Chu kỳ / kênh, 3 kênh (REQ-01 ≤ 100) | 12, **36** (cố định, không phụ thuộc dữ liệu) |
| 12 571 vector × 3 kênh qua MMIO | 0 mismatch, 0 lệch thanh ghi làm việc so `vec_trace.csv` |
| 2 400 bước vòng kín, 3 kênh trong một START | 0 mismatch, CYCLE_LAST = 36 mọi bước |
| L_MUL = 1 / 3 (toàn bộ vector kênh 0) | 0 mismatch; 11 / 13 chu kỳ mỗi kênh |

Đường găng một kênh là chuỗi cộng/so sánh (`D → pd → v → frz → I_new → u_sum → u`), nên chọn L_MUL = 2 (tầng 1 DSP,
tầng 2 làm tròn/dịch/bão hòa) để dễ đạt timing mà chỉ tốn 1 chu kỳ/kênh so với nhân tổ hợp. Nếu Tuần 5 thấy tầng
2 chưa đạt 50 MHz, thêm tầng 3: +3 chu kỳ cho cả lần tính, kết quả không đổi.

## D17. Đa chu kỳ so với song song (`results/w4_arch_compare.csv`)

| Kiến trúc | Bộ nhân 32×32 | 3 kênh (chu kỳ) |
| --- | --- | --- |
| Tuần tự, 1 MUL (chọn) | 1 | 36 |
| Gối kênh, 1 MUL | 1 | 25 |
| Tuần tự, 4 MUL, 2 ALU | 4 | 33 |
| 3 kênh song song | 12 | 11 |

Tăng bộ nhân 1 → 4 chỉ bớt 1 chu kỳ/kênh; song song hoàn toàn bớt 25 chu kỳ (0.5 µs mỗi vòng 1 ms) với giá ×12 DSP
và vi phạm REQ-03. Gối kênh nhanh hơn 30 % với cùng 1 bộ nhân nhưng cần thanh ghi làm việc riêng mỗi kênh và FSM
phức tạp hơn; mô hình đã chứng minh khớp bit, giữ làm phương án dự phòng.

## D18. Lưu trữ bằng flip-flop

Register file 3 kênh (≈ 1 540 bit) và thanh ghi làm việc (≈ 550 bit) dùng flip-flop: mux toán hạng cần đọc nhiều
thanh ghi cùng chu kỳ, M10K chỉ có 1–2 cổng đọc và đọc registered sẽ thêm 1 chu kỳ mỗi op. Tổng ≈ 2 150 register,
so với 3 879 register SoC đang dùng: chấp nhận được. Số liệu thật lấy từ Fitter ở Tuần 7.

## D19. RTL khối số học (Tuần 5): `q_mul`, `sat_addsub`, `clamp_cmp`

- **`q_mul.v`**: pipeline 2 tầng đúng microarch 2.1. Tầng 1 `p_q = a*b` (64 bit có dấu); tầng 2 cộng hằng làm tròn
  (`2^15` hoặc `2^30`), lấy `r[47:16]` / `r[62:31]`, bão hòa theo luật tràn D5. Mang `tag` theo phép nhân để
  `pid_core` biết ghi kết quả vào thanh ghi làm việc nào. Thanh ghi dữ liệu **không reset** để Quartus gói `p_q`
  vào thanh ghi ra của khối DSP; chỉ bit valid có reset bất đồng bộ như phần còn lại của SoC.
- **`sat_addsub.v`**: tổ hợp, mở rộng dấu 33 bit, tràn khi `s[32] ≠ s[31]`. **`clamp_cmp.v`**: tổ hợp, hai bộ so
  sánh có dấu, `y = lt ? lo : gt ? hi : x` (cùng thứ tự với `clamp()` của Python). Thanh ghi kết quả nằm trong
  `pid_core` (độ trễ 1 như lịch Tuần 4).
- **Kiểm phương trình trước khi mô phỏng**: `model/gen_unit_vectors.py` viết lại từng biểu thức bit của ba file RTL
  bằng Python (`rtl_q_mul`, `rtl_sat_addsub`, `rtl_clamp`) và so với `fixed.py` trên mọi vector, nên lỗi lát bit hoặc
  điều kiện tràn bị bắt ngay khi sinh vector. ModelSim kiểm phần còn lại (cú pháp, ngữ nghĩa signed của Verilog,
  pipeline, độ trễ).
- **Vector** (seed 20261112, `tb/vectors/unit_meta.txt`): `q_mul` 206 450 (1 225 cặp biên × 2 shift, 4 000 ca tie
  làm tròn chính xác, 100 000 ngẫu nhiên mỗi shift; 85 856 ca tràn), `sat_addsub` 102 450 (11 396 tràn),
  `clamp_cmp` 53 675 (17 199 x < lo, 16 564 x > hi). `tb_q_mul` phát liên tiếp có bubble ngẫu nhiên 1/8 chu kỳ và
  toán hạng rác khi bubble, kiểm độ trễ đúng 2 chu kỳ và mỗi phép nhân ra đúng một lần.
- **Tổng hợp riêng** (`fpga/qmul/`): `q_mul` kẹp giữa thanh ghi phát (có mux 2:1 mô phỏng mux toán hạng thật) và
  chân ảo, ràng buộc 50 MHz như SoC (`results/synth_q_mul_synth.csv`, Quartus Prime Lite 25.1, Cyclone V):

  | Chỉ tiêu | Kết quả | Yêu cầu |
  | --- | --- | --- |
  | Khối DSP | **3 / 112** (2 khối "Two Independent 18x18" + 1 khối "Sum of two 18x18") | REQ-03: ≤ 3 → đạt, **đúng bằng ngưỡng** |
  | ALM / register | 189 / 179 | — |
  | Fmax (Slow 85C / Slow 0C) | 120.19 / 118.12 MHz | ≥ 50 MHz (REQ-04) |
  | Slack setup xấu nhất (20 ns) | +11.534 ns | ≥ 0 |
  | Slack hold xấu nhất | +0.119 ns | ≥ 0 |

  Nhân có dấu 32×32 tốn 3 khối DSP trên Cyclone V (ghép từ các phép nhân 18×18), nên REQ-03 hết dư địa: mọi phép
  nhân khác trong `pid_core` (nếu lỡ viết thêm) sẽ vượt ngưỡng. Quy tắc cho Tuần 6: **chỉ có một lời gọi `q_mul`
  trong toàn bộ `pid_core`**, và kiểm lại Total DSP Blocks của cả SoC ở Tuần 7. Slack dư 11.5 ns nên giữ 2 tầng
  (L_MUL = 2, 36 chu kỳ cho 3 kênh); không cần tầng 3. Phương án thu về 1 tầng chưa thử vì không cần.
- **Kết quả ModelSim** (`results/w5_unit_tests.csv`, `tb/run_unit.do`): cả ba testbench PASS.

  | Testbench | Vector | Mismatch | Ghi chú |
  | --- | --- | --- | --- |
  | `tb_q_mul` | 206 450 | 0 | độ trễ sai 0, trùng lặp 0, 30 033 bubble, 236 489 chu kỳ |
  | `tb_sat_add` | 102 450 | 0 | 11 396 ca tràn |
  | `tb_clamp_cmp` | 53 675 | 0 | 17 199 ca x < lo, 16 564 ca x > hi |

  Các phương trình bit viết bằng Python đã khớp Golden trước đó, và RTL khớp ngay lần chạy đầu tiên.
