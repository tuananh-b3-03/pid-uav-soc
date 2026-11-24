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

## D19. RTL `pid_core` / `pid_mmio` (Tuần 6)

- **Bypass tại s4, s5.** Đầu ra `q_mul` chỉ hợp lệ đúng 1 chu kỳ (chu kỳ phát hành + 2). `t_db` (phát hành s2) và `t_i`
  (s3) được ALU đọc thẳng từ `q_y` ở s4 / s5; mọi kết quả nhân còn lại được chốt theo `tag` vào `w_tda / w_P / w_tdb / w_ti`
  và đọc từ thanh ghi (sẵn sàng + 1 ≤ chu kỳ dùng). `test_pid_rtl_static.py` kiểm tập (chu kỳ, toán hạng) dùng bypass
  đúng bằng tập suy ra từ lịch của mô hình.
- **So sánh thanh ghi làm việc** tại chu kỳ `commit` (s11) của từng kênh, không so từng chu kỳ: thanh ghi chốt từ bộ nhân
  trễ 1 chu kỳ so với mô hình, nhưng cả 12 giá trị (`u` lấy từ `c_u`) đã ổn định ở s11 và so được cho mọi kênh, kể cả khi
  chạy 3 kênh. Giám sát FSM riêng kiểm (s) đếm 0..11 liên tục, 12 chu kỳ busy / kênh.
- **Một `q_mul` duy nhất** (3 khối DSP = ngưỡng REQ-03); `pid_core` không có bản sao nào khác.
- **Register file nằm trong `pid_mmio`**, `pid_core` đọc qua bus phẳng `ch_regs`; kết quả quay về qua strobe `commit`
  (ghi OUT, I_STATE, D_STATE, E_PREV, P_DBG, Y_PREV ← MEAS, cờ) nên không có hai nguồn ghi: ghi bus khi BUSY bị bỏ.
- **Mặt nạ RW** `PID_CH_RW_MASK = 16'h0BFF` sinh từ `regmap.py` (một nguồn).
- **Không có iverilog/ModelSim trong môi trường soạn**: RTL được kiểm tĩnh (`model/test_pid_rtl_static.py`, 22 test, kèm
  đột biến) và bằng testbench tự kiểm chạy ở máy người dùng; kết quả mô phỏng thật nằm ở `results/w6_pid_tests.csv`.
- **Hồi quy đột biến** (`model/run_mutations.py`): M1–M6 sửa RTL ở bản sao trong `tb/mut/`, không đụng `rtl/`; cả
  6 phải bị `tb_pid_core` / `tb_pid_mmio` giết, kết quả `results/w6_mutations.csv`.

## D20. Tích hợp PID Engine vào SoC (Tuần 7)

- **Cửa sổ 0x0002_0000 không đổi**: `soc_top` đã có cổng slave từ Tuần 1; bật engine bằng macro `PID_MMIO_PRESENT`
  (Quartus: `VERILOG_MACRO` trong `pid_uav_soc.qsf`; ModelSim: `set PID 1` trong `run_tb.do`). Không có macro, ngân hàng
  scratch 64 × 32 bit trả lời như cũ, nên SoC vẫn build/mô phỏng được khi không có engine.
- **Self-test `tb_soc` test 9** đổi từ offset 0x00 / 0x13 sang 0x40 (KP kênh 0) / 0x53 (byte 3 của OUT_MAX kênh 0): hai ô
  này RW ở cả scratch bank lẫn `pid_mmio`, nên một chương trình tự kiểm chạy được ở hai bản build. Mã báo kết quả vẫn
  ghi vào 0x0002_0000 (= CTRL khi có engine): 0x600D_000C và 0xBAD0_00NN có CH_EN = 0, nên không bao giờ khởi động
  phép tính (START với CH_EN = 0 chỉ bật DONE).
- **Firmware bring-up** (`sw/main.c`) đọc ID: có engine thì chạy 1 bước kênh 0 (KP = 1, SP = 2, MEAS = 0.5 → u = 1.5,
  CYCLE_LAST = 12) và in qua UART; không có engine thì kiểm ghi/đọc KP như scratch.
- **F8** đo bằng `model/parse_quartus.py --compare results/w7_synth_baseline_nopid.csv`: tổng DSP (REQ-03), fmax mọi
  model (REQ-04), latch và multiple driver từ `map.rpt`, tài nguyên riêng `pid_mmio` / `pid_core` / `q_mul`. Bản build
  không có engine (Tuần 1–3): 2 811 ALM, 3 879 register, 0 DSP, 63.35 MHz (Slow 85 °C).

**Kết quả F8 (Quartus 25.1 Lite, `results/w7_synth_compare.csv`, firmware bring-up trong IMEM):**

| | Không có engine | Có engine | Ghi chú |
| --- | --- | --- | --- |
| ALM | 2 811 | 3 645 (+834) | `pid_mmio` 1 881, trong đó `pid_core` 706, `q_mul` 49 |
| Register | 3 879 | 4 004 (+125) | `pid_mmio` 2 227 (`pid_core` 423, `q_mul` 40) |
| DSP | 0 | 3 | REQ-03 đạt (≤ 3), toàn bộ ở `q_mul` |
| fmax Slow 85 °C / 0 °C | 63.35 / 64.17 MHz | 66.26 / 66.62 MHz | REQ-04 đạt (≥ 50); setup slack 4.907 ns, hold 0.167 ns |
| Latch / multiple driver | 0 / 0 | 0 / 0 | 1 cảnh báo 10240 là biến vòng for ở `regfile.v`, không sinh latch |

Chênh ALM/register nhỏ hơn kích thước `pid_mmio` vì ngân hàng scratch 64 × 32 bit (≈ 2 048 flip-flop) không còn được
nối khi có `PID_MMIO_PRESENT`. Register file + thanh ghi làm việc thật ≈ 2 230 register, sát ước lượng 2 150 ở D18.
fmax cao hơn bản không có engine là do biến thiên của Fitter (đường găng vẫn ở lõi CPU), không phải do engine.

**Kết quả mô phỏng SoC (ModelSim, Tuần 7):**

| Chạy | Kết quả |
| --- | --- |
| Self-test, bản scratch bank | `[PASS] all 12 tests passed in 4378 cycles` |
| Self-test, `set PID 1` (`pid_mmio`) | `[PASS] all 12 tests passed in 4378 cycles`: cùng số chu kỳ, cả 12 test đạt với engine thật |
| Firmware bring-up, `set PID 1; set FW 1` | `PID engine ID ok, u=0x00018000 cyc=0x0000000C -> PID compute ok`: CPU cấu hình, START, poll DONE, đọc OUT qua bus thật |

Lỗi gặp khi tích hợp: firmware đầu tiên tính địa chỉ kênh 0 là `0 × 0x40` (trùng khối chung) thay vì `0x40 × (k + 1)`; engine
tính ra u = 0 vì kênh 0 chưa được cấu hình. Sửa bằng macro `PID_CH_ADDR` của `sw/pid_regs.h`. F7 đầy đủ (64 bước vòng
kín 3 trục tự so với `bench_vectors.h`) thuộc Tuần 8.

## D21. Kiểm thử tích hợp SoC và đo end-to-end (Tuần 8)

- **Driver `sw/pid_hw.h`** (inline, không nhân/chia): cấu hình kênh (8 thanh ghi), SOFT_RST, một vòng 3 kênh hoặc 1 kênh,
  chờ DONE có giới hạn 1000 lần poll (quá hạn trả 0 → firmware báo lỗi, không treo). Chế độ cố định `AW_EN = D_SRC = 0b111`
  như Golden v1.0. Driver này dùng lại cho HIL ở Tuần 9–10.
- **Firmware F7 `sw/pid_test.c`**: 64 bước vòng kín × 3 trục, cùng `bench_vectors.h` với baseline phần mềm Tuần 3. Mỗi bước
  tự so `u` với `bv_u`, kiểm STATUS (START_ERR/WERR/timeout) và `CYCLE_LAST` (36 cho 3 kênh, 12 cho 1 kênh). Đo bằng bộ đếm
  chu kỳ như Tuần 3, trừ chi phí một cặp đọc bộ đếm (1 chu kỳ). Vùng đo chỉ có lệnh truy cập bus: con trỏ duyệt vector thay
  cho `k*12`, tránh `__mulsi3` do rv32i không có M. Kết quả in qua UART, `model/parse_hw_log.py` phân tích `tb/transcript`.
- **Chạy**: `make w8` hoặc `cd sw; make -B SRCS_C=pid_test.c`, chép hex vào `tb/` (không đụng `fpga/`),
  `vsim ... set PID 1; set FW 1; set CYC 2000000`. Sau đó khôi phục firmware bring-up.
- **Sửa Makefile**: rule tạo `build/` dùng `os.makedirs(exist_ok=True)` thay `mkdir -p` (lỗi trên Windows khi chạy `make -B`).

**Kết quả (ModelSim, 64 bước, `results/w8_hw_loop.csv`, `w8_speedup.csv`):**

| Phép đo | min / mean / max (chu kỳ) | Lỗi |
| --- | --- | --- |
| HW3: 1 vòng 3 kênh (ghi 6 + START, chờ DONE, đọc 3 OUT) | 69 / 69 / 69 | 0 |
| HW1: 1 kênh | 26 / 26 / 26 | 0 |
| Tách pha HW3: ghi / chờ / đọc | 18 / 43 / 14 | 0 |

- **F7 đạt**: 64 × 3 đầu ra khớp bit với Golden qua bus thật (kiểm lại REQ-02 ở mức SoC), `status_err` = 0,
  `CYCLE_LAST` = 36 / 12, không treo pipeline.
- **Thời gian xác định**: min = mean = max ở mọi phép đo (jitter 0), trong khi phần mềm có max gấp 2–3 lần min.
- **REQ-05 đạt**: 69 chu kỳ / 50 000 = **0.138 %** CPU ở 1 kHz (≤ 1 %); ước lượng 60–80 chu kỳ ở `microarch.md` đúng.
- **Tăng tốc so với phần mềm (3 kênh, mean)**: ×105.4 (float), ×70.7 (int64), ×48.1 (shift-add); so ca xấu nhất ×83–×147.
  Tải CPU giảm từ 11.4–20.3 % xuống 0.138 %.
- **Phân tích**: pha chờ 43 chu kỳ = 36 chu kỳ engine + ~7 chu kỳ poll/độ trễ bus. Ba pha cộng lại 75, lớn hơn HW3 là 6
  chu kỳ vì đo tách thêm hai lần đọc bộ đếm. CPU có thể làm việc khác trong 36 chu kỳ tính, nhưng ở 1 kHz điều đó
  chưa cần (REQ-05 đã có biên 7 lần).

## D22. Hạ tầng HIL: giao thức, firmware, host và kiểm trên RTL (Tuần 9)

- **Phân vai**: plant (`model/plant.py`, Iris tham chiếu, RK4) chạy ở PC trong `hil/hil_host.py`; SoC chạy firmware
  `sw/hil_fw.c` và tính PID trên engine. Mỗi bước 1 ms host gửi setpoint + gyro 3 trục (Q16.16), SoC trả u.
  Chạy **lock-step**, không thời gian thực: tiêu chí REQ-07 là trùng bit, không phải độ trễ (độ trễ đã đo ở D21).
  Ở 115200 baud một bước tốn ≈ 55 byte ≈ 4.8 ms, nên vòng thời gian thực 1 kHz qua UART là không khả thi; điều này
  không ảnh hưởng kết luận vì plant được giữ (ZOH) đúng Ts bất kể thời gian thật.
- **Khung UART**: `0xA5 | TYPE | LEN | payload | CRC-8` (poly 0x07, init 0, trên TYPE, LEN, payload), little-endian.
  PING → ID, phiên bản, BAUDDIV; CFG (100 byte: MODE = bit AW_EN/D_SRC của CTRL + 3 × 8 word cấu hình, rồi SOFT_RST);
  STEP (SEQ, R[3], Y[3]) → SEQ, U[3], STATUS, CYC (chu kỳ CPU ghi SP → đọc xong OUT), CYCLE_LAST; RESET; READY lúc khởi
  động; ERR (CRC, LEN, TYPE, OVERRUN, NOPID). SEQ và CRC để phát hiện mất/lệch khung; UART không có FIFO nên host chỉ
  gửi khung kế tiếp sau khi nhận đủ khung trả lời.
- **Kịch bản** (`hil/scenarios/*.json`, bảng hằng từng đoạn cho r và nhiễu tải):
  E1 step 3 trục + nhiễu tải, có nhiễu gyro (kịch bản Tuần 1, 800 bước); E2a/E2b bão hòa kéo dài với AW_EN = 1 / 0
  (kịch bản `w3_antiwindup.py`, 2500 bước); E3a/E3b setpoint nhảy bậc với D_SRC = 1 / 0 (300 bước).
  MODE ghi qua CFG nên cùng một firmware chạy cả hai biến thể của E2 và E3 (REQ-06 kiểm qua thanh ghi).
- **Ba backend**: `golden` (Golden v1.0 làm thiết bị); `fpga` (pyserial; Golden chạy song song với cùng đầu vào,
  sai khác U hoặc SAT/AWF/OVF bị đếm ngay ở bước xảy ra); `sim` (board chưa có): chạy vòng kín với Golden, ghi mọi
  byte host → SoC thành `tb/hil_stim_<id>.hex`, `tb_soc` phát lại vào `uart_rxd` (lock-step theo số byte trả lời,
  `+uart_in/+uart_out/+baud`), firmware HIL build với 8 chu kỳ/bit, rồi so từng khung trả lời của RTL với Golden.
  Plant tất định (seed cố định), nên RTL trả đúng mọi khung ⇔ vòng kín chạy trên RTL trùng vòng kín Golden
  (trước khung sai đầu tiên hai vòng giống hệt nhau). Đây là bằng chứng REQ-07 trên RTL; Tuần 10 lặp lại trên board.
- **Kiểm trước khi chạy ModelSim** (không có mô phỏng RISC-V trong môi trường soạn): `hil_fw.c` biên dịch cho host với
  UART và PID Engine giả lập (engine = C reference `sw/pid_sw.c`), cho nhận đúng các byte host sinh ra: 5 kịch bản,
  6 400 bước, mọi khung trả lời trùng Golden; khung CRC sai, TYPE lạ, LEN sai đều trả ERR đúng mã và firmware vẫn
  trả lời PING sau đó. Bộ so khung của host phát hiện sai lệch 1 LSB ở một bước (thử bằng khung cố tình làm sai).
- **Kết quả Golden** (`results/w9_hil_golden.csv`, `results/plots/w9_hil.png`): E1 roll 35 ms / 4.5 % / 49 ms, pitch
  33 / 4.4 / 48, yaw 52 / 5.4 / 206 → đạt chỉ tiêu mục 4 spec; E2: thoát bão hòa 193 ms, vọt lố 0 % (AW bật) so với
  202 ms, 17.3 % (tắt), trùng `w3_antiwindup.csv`; E3 roll: u tại bước setpoint 260.5 (D_SRC = 1) so với 500 bão hòa
  (D_SRC = 0).

**Kết quả trên RTL** (`--backend sim`, ModelSim 2020.1, `results/w9_hil_sim.csv`, `hil/logs/*_sim.csv`):

| Kịch bản | Bước | Mismatch | Lỗi | Chu kỳ mô phỏng | Thời gian vsim |
| --- | --- | --- | --- | --- | --- |
| E1 | 800 | 0 | 0 | 3 692 124 | 127 s |
| E2a / E2b | 2500 / 2500 | 0 / 0 | 0 / 0 | 11 513 824 mỗi kịch bản | 383 / 375 s |
| E3a / E3b | 300 / 300 | 0 / 0 | 0 / 0 | 1 391 624 mỗi kịch bản | 47 / 47 s |

- **REQ-07 trên RTL đạt**: 6 400 bước vòng kín, mọi U[3] và cờ SAT/AWF/OVF trùng Golden, STATUS không có
  START_ERR/WERR, CYCLE_LAST = 36 ở mọi bước, không khung lỗi hay mất khung. Các metric E1–E3 trên RTL trùng Golden
  (hệ quả trực tiếp của 0 mismatch), nên **REQ-06 cũng đạt qua HIL**: E2 vọt lố 0 % so với 17.3 %, E3 Δu 260.5 so với 500.
- **CYC = 91 chu kỳ/bước**, cố định, lớn hơn 69 của D21 vì vùng đo trong `do_step` còn gồm việc ghép byte của khung
  thành word (compiler được phép xếp các lệnh không-volatile này sau lần đọc bộ đếm đầu) và đọc biến `mode`.
  Số 69 chu kỳ của D21 vẫn là số đo end-to-end chuẩn cho REQ-05; 91 chu kỳ vẫn chỉ 0.18 % CPU ở 1 kHz.
- Một bước HIL trong mô phỏng ≈ 4 600 chu kỳ, gần như toàn bộ là truyền UART (55 byte × 10 bit × 8 chu kỳ).

## D23. Chuẩn bị chạy trên board (Tuần 10)

Board DE10-Standard chưa mượn được, nên Tuần 10 chia hai phần: chuẩn bị và kiểm mọi thứ không cần board (xong),
rồi chạy theo `docs/board_runbook.md` khi có board (chưa làm).

- **Ba ảnh FPGA dựng sẵn** (`fpga/board.py build all`, `make board_build`): `hil` (`hil_fw.c`, 115200 baud), `f7`
  (`pid_test.c`), `bench` (`bench_main.c -DNO_F32`; soft-float cần IMEM 32 KB nên chỉ có trong mô phỏng). Firmware
  nằm trong khởi tạo IMEM nên mỗi firmware là một lần compile; script giữ `.sof` theo tên, chép firmware đã dùng
  thành `output_files/firmware_<tên>.hex`, in slack setup và trả `fpga/firmware.hex` về bring-up. Nạp:
  `fpga/board.py program <tên>` (đọc `jtagconfig` để tìm cáp và vị trí FPGA 5CS… trong chuỗi JTAG).
- **Kiểm ảnh board trong ModelSim**: `hil_host.py --backend sim --sim-baud 434` chạy đúng file hex sẽ nạp (115200
  baud, 4 340 chu kỳ/byte) vài bước; kết quả ghi riêng (`*_simboard.csv`, `w10_hil_sim_board_image.csv`).
- **Kiểm backend `fpga` không cần board**: `hil_fw.c` build cho PC (UART giả lập, engine = C reference `pid_sw.c`)
  chạy sau một cổng serial ảo (pty); `hil_host.py --backend fpga` nói chuyện với nó qua pyserial như với board.
  Kết quả: PING đúng ID và BAUDDIV, E1 + E3a + E3b 1 400 bước 0 mismatch; sai 1 LSB cố ý ở một bước bị đếm đúng
  1 mismatch đúng bước đó; "board" chết giữa chừng → báo `LỖI giao tiếp`, REQ-07 KHÔNG ĐẠT, không traceback.
- **Công cụ UART** (`hil/uart_tool.py`): `list`, `loopback` (kiểm adapter trước khi cắm board), `ping` (khứ hồi),
  `capture` (ghi log text của `pid_test.c` / `bench_main.c` để đưa vào `parse_hw_log.py` / `parse_bench_log.py`).
- **Kết quả board tách khỏi kết quả mô phỏng**: `parse_hw_log.py --source board` → `w10_board_hw_loop.csv`,
  `w10_board_speedup.csv` (dùng baseline đo trên board nếu có); HIL → `hil/logs/*_fpga.csv`,
  `results/w10_hil_board.csv`. `model/w10_board_compare.py` so board với ModelSim: cùng RTL, cùng firmware, bộ nhớ
  on-chip 1 chu kỳ nên kỳ vọng trùng khít cả số chu kỳ; khác biệt nghĩa là mô phỏng không mô tả đúng phần cứng.
- **Timing đã sẵn cho board**: setup slack +4.907 ns ở Slow 85 °C (D20); UART_RXD, KEY, SW qua bộ đồng bộ 2 FF
  trong RTL và là false path trong SDC.

Kết quả board (B1–B5 trong runbook) ghi ở đây khi chạy.

## D24. Kiểm chứng mở rộng và báo cáo (Tuần 11)

Board vẫn chưa có, nên Tuần 11 mở rộng kiểm chứng bằng Golden và RTL, rồi viết Chương 4–6 của báo cáo.

- **Khung `CFG_LIVE` (0x05), firmware HIL v2**: ghi cấu hình 3 kênh + MODE mà **không SOFT_RST** (I, D, Y_PREV, E_PREV,
  FIRST giữ nguyên), MODE mới có hiệu lực ở lần START kế tiếp. Đây là trường hợp dùng thật của "gain là thanh ghi":
  gain scheduling giữa chuyến bay. Host thêm sự kiện `events: cfg_live` trong kịch bản; Golden đổi `cfg`, `aw_en`,
  `d_on_meas` của kênh mà giữ trạng thái. Kịch bản còn có thể đặt plant (`J`, `tau_m`, `k_u`) và gain riêng từng trục;
  kịch bản dài đánh dấu `"sim": false` không chạy trong `--backend sim --scenario all`.
- **E4** (`hil/scenarios/E4_gainsched.json`): plant nặng J × 1.5, k_u × 0.5 (sweep: gain danh định không đạt). Gain danh
  định → bước 50 deg/s không xác lập trong cửa sổ đo; 400 ms đổi sang gain sweep đã tune lại qua CFG_LIVE → bước kế tiếp
  roll 43 ms / 7.4 % / 131 ms, pitch 53 / 4.6 / 77, yaw 96 / 2.0 / 144, đạt chỉ tiêu mục 4. Δu ngay lúc đổi gain
  8.5–15.8 PWM (e ≈ 0, I giữ nguyên). 800 ms đổi D_SRC yaw = 0 (kiểm MODE đổi giữa chừng).
- **E5** (`E5_soak.json`, 30 s, 30 000 bước): setpoint ngẫu nhiên mỗi 0.2–0.6 s (±150 / ±100 deg/s), nhiễu tải ngẫu
  nhiên, nhiễu gyro, seed cố định. Golden: 0 bước OVF; bão hòa 1.8 / 4.0 / 10.6 % thời gian; AWF 553 / 1195 / 3187 bước.
  Mô phỏng RTL cần ~140 triệu chu kỳ (~70 phút) nên để cho board (~2.5 phút ở 115 200 baud).
- **Sweep HIL** (`hil/sweep_hil.py`): 27 lần chạy, lần i ghép plant thứ i của 3 trục trong `sweep_plant.csv` và nạp gain
  sweep đã chọn qua CFG. Golden fixed-point: **81/81 trục×plant đạt chỉ tiêu**, kết luận trùng sweep float 81/81, chênh
  lệch lớn nhất fixed − float: rise 0, vọt lố 0, settle 1 ms; 0 bước OVF; |u| ≤ 500 (`results/w11_sweep_hil_golden.csv`,
  `plots/w11_sweep_hil.png`). RTL (ModelSim, `make w11_sim`): 3 plant góc S01, S14, S27 đạt 9/9 cặp trục × plant, 0 mismatch, 0 lỗi, fixed − float = 0 ở cả 3 chỉ tiêu, trùng từng dòng với Golden (`results/w11_sweep_hil_sim.csv`).
- **Kiểm trước khi chạy ModelSim**: firmware v2 build cho PC (UART giả lập, engine = `pid_sw.c`): E1, E2a, E3b, E4 và
  3 000 bước đầu E5 trả đúng mọi khung; qua cổng serial ảo `--backend fpga` 31 000 bước (E4 + E5) 0 mismatch, sweep 3
  plant 0 mismatch; lỗi cố ý 1 LSB ở bước 599 bị đếm đúng 1 mismatch tại k = 599.
- **Báo cáo**: Chương 4 (datapath, q_mul, FSM, MMIO, đa chu kỳ vs song song), Chương 5 (MMIO trong SoC, driver, giao
  thức HIL, build), Chương 6 (phương pháp, đơn vị/RTL/đột biến, hiệu năng, HIL, kiểm chứng mở rộng, tài nguyên, board,
  bảng REQ). Bảng mới sinh từ `results/` bằng `report/scripts/make_tables.py` (thêm thoát `^ ~ { }`); mục chờ số liệu
  RTL/board đánh dấu `\cho{...}` (màu cam). Biên dịch thử bằng XeLaTeX: 30 trang, không lỗi.

**Kết quả RTL (ModelSim, firmware HIL v2, BAUDDIV 8):** E4 1 000 bước, 0 mismatch, 0 lỗi, 88 chu kỳ CPU/bước; các chỉ tiêu sau khi đổi gain trùng Golden (`results/w11_hil_sim.csv`). Sweep 3 plant góc: 3 × 800 bước, 0 mismatch, 0 lỗi, 9/9 đạt. Còn chờ board: E5 (30 000 bước) và B1–B5.

## D25. Kiểm board khi chưa có UART (Tuần 10, bổ sung)

Board đã có nhưng chưa có adapter USB-UART, nên các bước B1–B4 (đều qua UART) chưa chạy được. Hai kiểm chứng đọc bằng LEDR:
- Ảnh `f7` (sẵn có): `pid_test.c` đặt LEDR = 0x155 khi PASS, 0x2AA khi FAIL.
- Ảnh `ledtest` mới (`sw/ledtest.c`): chạy lại các bài đo F7 một lần lúc khởi động (cùng vector và cách đo), hiển thị ID,
  CYCLE_LAST, chu kỳ HW3 / HW1, số lỗi lên LEDR theo SW[3:0] (byte chọn bằng SW4), mẫu 0xA55A để kiểm dây LEDR, kiểu LEDR theo SW,
  nhấp nháy 1 Hz để bấm giờ kiểm xung 50 MHz, chạy đèn; KEY[0] reset. In thêm một dòng `LEDTEST,...` ra UART (dùng cho ModelSim
  và khi đã có adapter).
- Kỳ vọng: ID 0x50494410, CYCLE_LAST 36 / 12, HW3 69, HW1 26 (đúng `results/w8_hw_loop.csv`), 0 lỗi. `model/w10_ledtest.py`
  đối chiếu số đọc từ LEDR (`--set`) hoặc dòng UART / transcript (`--log`) với kỳ vọng, ghi `results/w10_board_ledtest.csv`
  (hoặc `w10_ledtest_sim.csv` với ModelSim). `make ledtest_sim` chạy firmware trên RTL và đối chiếu.
- Biên dịch thử bằng clang rv32i: sạch (-Wall -Wextra), 4.6 KB; gcc rv32i và Quartus do `board.py build ledtest` thực hiện.
- Lưu ý: `fpga/output_files/pid_uav_soc.sof` chỉ là bản copy của lần compile gần nhất (hil), không phải ảnh bring-up.
- Chưa kiểm được không UART: ping, HIL E1–E5 (REQ-07 trên board), bảng chu kỳ tách pha, SW baseline.

## D26. Kết quả trên board DE10-Standard (Tuần 10, B1 và B2)

Đã có board và adapter USB-UART 3.3 V (COM7; GPIO[0] → RX adapter, GPIO[1] ← TX adapter, GND chung). Nạp ảnh `hil` (firmware v2) qua Programmer.
- **B1:** `uart_tool.py ping`: ID 0x50494410 (PID Engine ok), firmware HIL v2, BAUDDIV 434 (= 115 207 baud ở 50 MHz), 20/20 PING, khứ hồi 1.40–1.66 ms.
  Sửa lỗi của công cụ: khi không có trả lời, dòng tổng kết tính "20 − số lỗi" nên báo nhầm 19/20 (thực tế gửi đúng 1 lần, 0 trả lời);
  nay đếm số trả lời thật và báo `PING FAIL` khi bằng 0.
- **B2:** `hil_host.py --backend fpga --scenario all` (E1, E2a, E2b, E3a, E3b, E4, E5): **37 400 bước, 0 mismatch, 0 lỗi → REQ-07 đạt trên board**;
  88 chu kỳ CPU/bước (bằng ModelSim). E1 roll/pitch/yaw rise 35/33/52 ms, vọt lố 4.5/4.4/5.4 %, settle 49/48/206 ms; E2 thoát bão hòa 193 ms (AW) so với 202 ms (tắt),
  vọt lố 0.0 % so với 17.3 %; E3 u tại bước setpoint 260.5 so với 500; E4 sau CFG_LIVE roll 43/7.4/131, pitch 53/4.6/77, yaw 96/2.0/144 (bằng RTL), Δu lúc đổi gain
  −12.0/−8.5/−15.8; E5 30 000 bước trong 170.2 s, bão hòa 1.84/3.98/10.6 %, AWF 553/1195/3187, 0 OVF (bằng Golden).
  Ghi vào `results/w10_hil_board.csv`, `results/plots/w10_hil_board.png`, `hil/logs/*_fpga.csv`.
- Còn lại: B3 (`f7`, HW3 = 69), B4 (`bench`), B5 (`make board_compare`) và ảnh `ledtest` (D25).

### D26 (tiếp). B3, B4, B5 và sự cố adapter
- **B3** (`f7`): HW3 69/69/69, HW1 26, HW3_WR / WAIT / RD 18 / 43 / 14, CYCLE_LAST 36 / 12, status_err 0, `PIDTEST PASS` → REQ-05 0.138 % trên board.
  `ledtest` qua UART (`results/w10_board_ledtest.csv`): 15/15 mục trùng kỳ vọng.
- **B4** (`bench`, 16 KB, không float): MUL_I64 52/260/780, MUL_SA 11/168/384, PID1_I64 431/1620/3366, PID3_I64 1326/4881/10131,
  PID1_SA 235/1084/1889, PID3_SA 738/3316/5719, 0 lỗi; trùng `w3_sw_baseline.csv`. Tăng tốc 3 kênh (theo trung bình) ×70.7 (int64), ×48.1 (shift-add).
- **B5** (`w10_board_compare.py`): 17 mục đo trên board, 0 khác mô phỏng (`results/w10_board_vs_sim.csv`). Chưa chạy trên board: sweep S01/S14/S27 (tùy chọn).
- **Sự cố adapter USB-UART**: hai lần `capture` nhận một khúc cuối của lần in trước lặp lại liên tục ("ND\r\n", rồi khúc 45 byte
  `overhead_pair…END`). Lần tháo dây TX của board vẫn nhận 383 KB trong ≤ 5 s (> 6 lần dung lượng 115 200 baud) → nguồn là adapter/driver
  trên PC, không phải board. Rút cắm lại adapter và mở `capture` trước khi bấm KEY[0] thì hết. `uart_tool.py capture` nay phát hiện dữ liệu
  lặp chu kỳ và báo lỗi.
- **Sweep 81 plant trên board** (`sweep_hil.py --backend fpga`): 27 lần × 800 bước = 21 600 bước, 0 mismatch, 0 lỗi, 81/81 đạt, trùng kết luận float 81/81,
  chênh lệch fixed − float lớn nhất: rise 0, vọt lố 0, settle 1 ms; 0 OVF (`results/w11_sweep_hil_fpga.csv`, 123 s). B5 cập nhật: 20 mục, 0 khác mô phỏng.
  Tổng HIL trên board: 59 000 bước, 0 mismatch.

## D27. PID v1.1: mở rộng tính năng, tối ưu kiến trúc và layout ASIC sky130 (2026-11-23 → 24)

**P1. Golden v1.1 + RTL + C + driver.** Bốn tính năng thêm, tắt mặc định (tắt cả bốn → trùng bit v1.0):
setpoint weighting (BETA), feedforward (FF), slew limit (SLEW_R, cờ SLW), shadow + COMMIT (PEND khi BUSY).
Register map v1.1 (ID 0x5049_4411): EXT_CTRL 0x20, FF0–2 0x24–0x2C, EXT_STATUS 0x30, bank 1 mỗi kênh (BETA, SLEW_R, U_PREV);
0x10–0x1C để trống cho timer của bản enhanced. Lịch khóa 14 chu kỳ/kênh (42 cho 3 kênh, REQ-01 ≤ 100), vẫn 1 q_mul + 1 ALU + 1 CMP.
P2a: prefetch toán hạng kênh kế tiếp (thêm cổng `srst` để SOFT_RST + START cùng lần ghi không nạp state cũ).
Kiểm: vector v1.0 37 713 + 2 400 bước và v1.1 25 401 bước, 0 lệch; 15 ca MMIO; C reference 12 571 + 8 467 bước, 0 lệch;
SoC F7 HW3 76 chu kỳ, CPU load 0,152 %; HIL RTL 7 400 bước, 0 lệch.

**P2. So sánh phương án (OpenLane `--quick`, 20 ns, cho phép nghẽn — chỉ so tương đối).**

| Phương án | Diện tích µm² | Slack ss (ns) | Công suất mW | Chu kỳ/kênh |
|---|---|---|---|---|
| v1.1 (SHADOW=1) | 472 332 | −6,71 | 48,7 | 14 |
| v1.1 SHADOW=0 | 370 148 | −5,55 | 37,2 | 14 |
| P2v1 bộ nhân 3 tầng | 456 802 | −8,51 | 44,7 | 15 |
| P2v2 hai ALU | 474 707 | −13,28 | 52,0 | 13 |

Quyết định: bỏ P2v1 và P2v2 (đã xóa mã, chỉ giữ số liệu này). Đường găng không ở bộ nhân mà ở bộ đếm bước `s` →
cây fanout → giải mã `case (s)` của mux toán hạng; thêm ALU làm mux rộng hơn nên tệ hơn. Shadow tốn ~22 % diện tích, giữ lại
(tham số `SHADOW`, mặc định 1) để đủ tính năng.

**P3a. Giải mã bước one-hot có thanh ghi.** `st[13:0]` chạy song song với `s`; mux ALU/CMP viết AND-OR one-hot; bit SPW/FF/SLEW
nạp ở prefetch. Không đổi hành vi hay số chu kỳ; toàn bộ vector 0 lệch (commit d27e644).

**P3. Layout cuối (OpenLane 2.3.10, sky130A, sky130_fd_sc_hd).** Lần 1 ở 30 ns: DRC/LVS sạch nhưng setup ss −1,26 ns,
hold ff −0,018 ns. Phân tích STA lại cùng layout ở 32 ns: setup đạt 9 góc. Chạy lại cả flow ở 32 ns với biên hold 0,2 ns
(`config_final32.json`, util 30 %, density 40 %, AREA 0, chèn diode):

| Chỉ số | Kết quả |
|---|---|
| Xung nhịp | 32 ns (31,25 MHz); tt cho phép ≈ 66 MHz |
| Setup xấu nhất | +0,60 ns (ss 100 °C 1,60 V, max RC) |
| Hold xấu nhất | +0,19 ns (ff −40 °C 1,95 V) |
| DRC KLayout / Magic / LVS / route DRC | 0 / 0 / 0 / 0 |
| Diện tích cell / die | 492 723 µm² / 1,02 × 1,03 mm |
| Công suất | 20 mW |
| Còn lại (không chặn) | 4 223 cảnh báo slew, 695 cảnh báo cap |

Số liệu: `results/asic_runs.csv`, `results/asic_final_metrics.json`, `results/asic_final_v11_sta32.csv` (STA lại layout 30 ns, run đã xóa); ảnh
`results/plots/asic_final_layout.png`. Bài học: máy 15 GB RAM chỉ chạy một OpenLane mỗi lúc; định tuyến chi tiết khi nghẽn
mất > 2 giờ → khi dò phương án nên dừng ở STA sau global route.

**F8 FPGA (Quartus 25.1, Cyclone V, sign-off `v1.1-p3` PASS: fast_regress, Quartus, Questa suite 4/4, pytest 97).**

| Chỉ số (cả SoC) | Không PID | PID v1.0 | PID v1.1 (P3a) |
|---|---|---|---|
| ALM | 2 811 | 3 645 | 5 503 (PID ≈ 3 710) |
| Thanh ghi | 3 879 | 4 004 | 6 328 |
| DSP | 0 | 3 | 3 |
| Fmax slow 85 °C (MHz) | 63,35 | 66,26 | 65,4 |
| Setup / hold slack @50 MHz (ns) | 4,214 / 0,168 | 4,907 / 0,167 | 4,710 / 0,142 |

REQ-03 (DSP) và REQ-04 (Fmax ≥ 50 MHz) đạt; setup ≥ 1,0 ns đạt. PID v1.1 tốn thêm ~1 860 ALM so với v1.0, chủ yếu do
bản shadow và mux thanh ghi rộng (giống kết quả ASIC). Số liệu: `results/p3_fpga_synth_v11.csv`, `results/p3_fpga_compare.csv`
(dữ liệu v1.0 của báo cáo giữ nguyên).
