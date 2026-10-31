# pid-uav-soc — Fixed-Point PID Flight Control Engine cho RISC-V UAV SoC

Tuần 1 (PID float, plant tham chiếu, audit SoC) và Tuần 2 (Golden Model Q16.16/Q1.31 v0.9, phân tích lượng tử hóa) đã xong.

## Cài đặt (một lần)

```bash
python -m venv .venv
# Windows: .venv\Scripts\activate      Linux/macOS: source .venv/bin/activate
pip install -r requirements.txt
```

## Lệnh thường dùng

| Việc | Lệnh (có `make`) | Lệnh (Windows, không `make`) |
| --- | --- | --- |
| Test thư viện fixed-point | `make test` | `python -m pytest model -q` |
| Step response 3 trục (float) | `make w1` | `python model/run_w1_step.py` |
| Dò gain cho một trục | `make tune AXIS=roll` | `python model/tune_w1.py roll` |
| Quét plant ±50 %, tune lại | `make sweep` | `python model/sweep_plant.py --retune` |
| Phân tích float vs fixed (Tuần 2) | `make w2` | `python model/analyze.py` (`--quick` bỏ sweep Ts) |

Kết quả ra `results/` (CSV) và `results/plots/` (PNG).

## Có gì sẵn

| File | Vai trò | Trạng thái |
| --- | --- | --- |
| `model/fixed.py` | Số học Q16.16 / Q1.31 bit-accurate (nhân, làm tròn, bão hòa, hex I/O) | Xong, 14 test pass |
| `model/test_fixed.py` | pytest; các ca biên ở đây = directed vector cho `tb_q_mul.v` Tuần 5 | Xong |
| `model/plant.py` | Motor lag + vật rắn 1 trục + gyro (nhiễu, lượng tử 16.4 LSB per deg/s) | Plant tham chiếu 3DR Iris (PX4 SITL), nguồn ở `docs/spec.md` mục 3 |
| `model/pid_float.py` | PID float đúng phương trình phần cứng (D on measurement, clamping anti-windup) | Xong |
| `model/run_w1_step.py` | Mô phỏng vòng kín 3 trục, đo rise/overshoot/settle, vẽ đồ thị | Xong |
| `model/tune_w1.py` | Grid search gain, ưu tiên Kp nhỏ nhất đạt chỉ tiêu | Xong |
| `model/sweep_plant.py` | Quét J, τ_m, k_u × {0.5, 1, 1.5}: độ bền gain danh định, `--retune` để tune lại từng plant, kiểm dải Q16.16 | Xong (81/81 plant đạt sau tune lại) |
| `model/pid_fixed.py` | **Golden Model v0.9** bit-accurate: thứ tự phép toán a–d, anti-windup, FIRST, D_SRC, cờ SAT/AWF/OVF, trace 12 thanh ghi làm việc | Xong (Tuần 2) |
| `model/test_pid_fixed.py` | pytest: luật tràn bit [63:47]/[63:62] của RTL, `>>` ≡ `>>>`, tuân thủ đặc tả 5000 bước, khớp bit với Tuần 1, RMS Δu < 1 | Xong, 23 test |
| `model/analyze.py` | Bảng lượng tử hóa hệ số, float vs fixed, sweep định dạng × Ts, range analysis ca xấu nhất | Xong (Tuần 2) |
| `docs/spec.md` | Đặc tả: audit SoC, REQ-01…07, plant tham chiếu, chỉ tiêu | Xong (Tuần 1) |
| `docs/decisions.md` | Decision log: rời rạc hóa, định dạng, làm tròn, thứ tự phép toán, chính sách tràn | Xong (Tuần 2) |

## Tuần 1 — việc của bạn

1. Điền `docs/spec.md` mục 1 (audit SoC) bằng cách đọc RTL lõi và chạy Quartus trên SoC hiện tại.
2. Plant tham chiếu (J, τ_m, k_u, nhiễu gyro) lấy từ 3DR Iris PX4 SITL, nguồn ở `docs/spec.md` mục 3, `DEFAULT_AXES` trong `model/plant.py`. Đổi khung → sửa ở đó rồi tune lại.
3. `python model/tune_w1.py roll` (và pitch, yaw) → chép gain vào `GAINS` trong `model/run_w1_step.py`.
4. `python model/run_w1_step.py` → cả 3 trục PASS; `results/plots/w1_step_float.png` là deliverable Tuần 1.
5. Commit, gắn tag `w1-done`.

Gain hiện tại tune cho plant tham chiếu 3DR Iris. Đuôi tiến chậm về setpoint sau overshoot là do Ki nhỏ (Ti = Kp/Ki ≈ 0.5 s). PID engine không phụ thuộc plant: đổi khung chỉ cần tune lại gain (`python model/sweep_plant.py --retune`).

## Tuần 2 — kết quả

`python model/analyze.py` → `results/w2_coef_quant.csv`, `w2_float_vs_fixed.csv`, `w2_format_ts.csv`, `w2_range.csv`,
`w2_closed_loop_fixed.csv` (chuỗi r, y, u dạng hex cho gen_vectors Tuần 3) và `results/plots/w2_float_vs_fixed.png`,
`w2_format_ts.png`. Kết luận và số liệu ở `docs/decisions.md`. Commit, gắn tag `w2-done`.

## Quy ước bất biến

- Golden Model Python là đặc tả chuẩn: C và RTL lệch 1 bit là lỗi.
- Làm tròn: `floor(x·2^k + 0.5)` ở mọi tầng — không dùng `round()` của Python.
- Thứ tự phép toán PID cố định như trong docstring `model/pid_float.py`; FSM phải theo đúng thứ tự này.
