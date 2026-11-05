# pid-uav-soc — Fixed-Point PID Flight Control Engine cho RISC-V UAV SoC

Tuần 1 (PID float, plant tham chiếu, audit SoC), Tuần 2 (Golden Model Q16.16/Q1.31, phân tích lượng tử hóa) và
Tuần 3 (Golden Model **v1.0** đóng băng ở tag `golden-v1.0`, test vector, C reference khớp bit, SW baseline đo trên RV32I) đã xong.
Tuần 4: register map, vi kiến trúc (datapath, FSM, lịch 36 chu kỳ cho 3 kênh) và vplan, kiểm bằng mô hình chu kỳ khớp bit.
Tuần 5: RTL các khối số học `q_mul`, `sat_addsub`, `clamp_cmp` + testbench tự kiểm + tổng hợp riêng `q_mul`.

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
| Anti-windup và D-kick (Tuần 3) | `make w3` | `python model/w3_antiwindup.py` |
| Sinh test vector + `sw/bench_vectors.h` | `make vectors` | `python model/gen_vectors.py` |
| C reference trên host (gcc x86) | `make hosttest` | `cd sw; gcc -O2 -Wall -Wextra -o th.exe test_host.c pid_sw.c; .\th.exe ..\tb\vectors` |
| Build / nạp firmware bring-up | `make fw` / `make fw_install` | `cd sw; make; make install` |
| Self-test lõi trong ModelSim | `make sim` | `cd tb; vsim -c -do run_tb.do` |
| Đo SW baseline (int64, shift-add) | `make bench` | xem mục Tuần 3 |
| Đo cả soft-float (IMEM 32 KB, **chỉ mô phỏng**) | `make bench32k` | xem mục Tuần 3 |
| Sinh register map (md, `.h`, `.vh`, `.tex`) (Tuần 4) | `make regmap` | `python model/regmap.py` |
| Mô hình kiến trúc chu kỳ + hình (Tuần 4) | `make w4` | `python model/pid_arch.py` (`--quick` bỏ bớt) |
| Vector + test đơn vị RTL (Tuần 5) | `make unit` | `python model/gen_unit_vectors.py; cd tb; vsim -c -do run_unit.do; cd ..; python model/parse_unit_log.py tb/transcript` |
| Tổng hợp riêng `q_mul` (Tuần 5) | `make qmul_synth` | `cd fpga/qmul; quartus_sh --flow compile q_mul_synth; cd ../..; python model/parse_quartus.py q_mul_synth` |
| Sinh bảng/hình cho báo cáo | `python report/scripts/make_tables.py` | như bên trái |
| Đưa firmware bring-up về `tb/` sau khi đo | `make fw_restore` | `Copy-Item tb\firmware_bringup.hex tb\firmware.hex` |

Kết quả ra `results/` (CSV) và `results/plots/` (PNG).

Trên Windows, các target firmware/ModelSim cần `riscv-none-elf-gcc`, `vsim` và bộ lệnh Unix của Git for Windows
trong PATH: `$env:Path += ";D:\Git\usr\bin"` (đường dẫn theo nơi cài Git). Nếu Python báo `UnicodeEncodeError`,
chạy `$env:PYTHONUTF8 = 1` trước.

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
| `model/pid_fixed.py` | **Golden Model v1.0** bit-accurate (tag `golden-v1.0`): thứ tự phép toán a–d, anti-windup, FIRST, D_SRC, preset I_STATE, cờ SAT/AWF/OVF, trace 12 thanh ghi làm việc | Đóng băng (Tuần 3) |
| `model/test_pid_fixed.py` | pytest: luật tràn bit [63:47]/[63:62] của RTL, `>>` ≡ `>>>`, tuân thủ đặc tả 5000 bước, khớp bit với Tuần 1, RMS Δu < 1 | Xong, 23 test |
| `model/analyze.py` | Bảng lượng tử hóa hệ số, float vs fixed, sweep định dạng × Ts, range analysis ca xấu nhất | Xong (Tuần 2) |
| `model/w3_antiwindup.py` | So sánh none / limit / clamping / back-calculation; định lượng D-kick | Xong (Tuần 3) |
| `model/gen_vectors.py`, `test_w3_vectors.py` | 12 571 bước vector (directed, random, vòng kín) → `tb/vectors/`; pytest phát lại qua Golden | Xong (Tuần 3) |
| `model/parse_bench_log.py` | Transcript ModelSim → `results/w3_sw_baseline.csv` | Xong (Tuần 3) |
| `sw/q16.h`, `sw/pid_sw.c`, `sw/test_host.c` | C reference khớp bit với Golden (0 mismatch -O0…-Os); `pid_sw_sa.c` dùng nhân shift-add | Xong (Tuần 3) |
| `sw/bench_main.c`, `sw/host.mk` | Firmware đo chu kỳ trên RV32I (tự kiểm với Golden); `host.mk` chạy test trên PC | Xong (Tuần 3) |
| `rtl/periph/cyc_cnt.v` | Bộ đếm chu kỳ 64 bit qua MMIO 0x0002_0150 | Xong, dùng trong đo baseline |
| `docs/spec.md` | Đặc tả: audit SoC, REQ-01…07, plant tham chiếu, chỉ tiêu, lập luận accelerator (mục 5) | Xong (Tuần 1, bổ sung Tuần 3) |
| `docs/decisions.md` | Decision log D1–D13: rời rạc hóa, định dạng, làm tròn, thứ tự phép toán, tràn, anti-windup, D-kick, vector, C reference | Xong (Tuần 3) |
| `docs/figures/soc_block.pdf` | Sơ đồ khối SoC có PID Engine (nguồn `soc_block_svg.py` → `soc_block.svg`) | Xong |
| `model/regmap.py` | Register map một nguồn → `docs/regmap.md`, `sw/pid_regs.h`, `rtl/pid/pid_regs.vh`, `report/tables/regmap_*.tex` | Xong (Tuần 4) |
| `model/pid_arch.py`, `test_pid_arch.py` | Mô hình chu kỳ FSM + datapath + MMIO; lập lịch tự động; chạy toàn bộ vector qua thanh ghi | Xong, 24 test |
| `model/w4_figures.py` | Hình datapath, lịch FSM, dạng sóng MMIO (sinh từ mô hình) | Xong |
| `docs/microarch.md`, `docs/vplan.md` | Vi kiến trúc cho RTL Tuần 5–6; kế hoạch kiểm chứng F1–F9 | Xong (Tuần 4) |
| `rtl/pid/q_mul.v`, `sat_addsub.v`, `clamp_cmp.v` | Khối số học của datapath (microarch mục 2.1–2.2) | Xong (Tuần 5), 3 testbench PASS |
| `model/gen_unit_vectors.py` | Vector F1–F3 từ `fixed.py` + mô hình phương trình bit của RTL đối chiếu Golden | Xong (Tuần 5) |
| `tb/tb_q_mul.v`, `tb_sat_add.v`, `tb_clamp_cmp.v`, `tb/run_unit.do` | Testbench tự kiểm, in `RESULT` + `[PASS]/[FAIL]`; `model/parse_unit_log.py` → `results/w5_unit_tests.csv` | Xong (Tuần 5) |
| `fpga/qmul/`, `model/parse_quartus.py` | Project Quartus tổng hợp riêng `q_mul` (virtual pin, 50 MHz); parser → `results/synth_<rev>.csv` | Xong (Tuần 5): `q_mul` 3 DSP, 120 MHz |
| `report/` | Khung báo cáo LaTeX 7 chương (XeLaTeX); `report/scripts/make_tables.py` sinh `tables/*.tex` và chép hình từ `results/` | Khung xong; nội dung viết dần |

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

## Tuần 3 — kết quả

- **Anti-windup:** chọn clamping (conditional integration): overshoot 0 % sau bão hòa, không cần phép nhân thứ 5 (D9).
- **D-kick:** D trên error đẩy u vượt U_max ở cả 3 trục; mặc định D_SRC = 1 (D trên measurement) (D10).
- **Vector:** `tb/vectors/` 12 571 bước, tất định; `vec_trace.csv` (1.9 MB) không commit, sinh lại bằng `make vectors` (D12).
- **C reference:** 0 mismatch trên toàn bộ vector (D13).
- **SW baseline trên RV32I** (`results/w3_sw_baseline.csv`): PID 3 kênh cần tối đa 10 131 chu kỳ (int64) / 5 719 chu kỳ
  (shift-add), tức 20 % / 11 % CPU ở 1 kHz, 50 MHz, trong khi REQ-05 cho ≤ 1 % → lý do làm accelerator (`docs/spec.md` mục 5).
  Soft-float (19.3 %) vượt IMEM 16 KB nên chỉ đo bằng `make bench32k` (IMEM 32 KB trong mô phỏng).

Đo lại baseline (Windows PowerShell, từ gốc repo):

```powershell
$env:Path += ";D:\Git\usr\bin"
make bench32k        # hoặc: make bench (không có soft-float)
make fw_restore
```

## Tuần 4 — kết quả

- **Register map** (D14): khối chung 0x00–0x3F, kênh k ở `0x40·(k+1)`, 16 word/kênh; sinh từ `model/regmap.py`.
- **Ngữ nghĩa MMIO** (D15): `ready` luôn 1, ghi khi BUSY bị bỏ + `WERR`, CFG_ERR từ chối START.
- **Vi kiến trúc** (D16): 1 bộ nhân 32×32 pipeline 2 tầng, 1 ALU, 1 CMP, tuần tự 3 kênh → **36 chu kỳ** (REQ-01 ≤ 100).
- **Kiểm chứng kiến trúc**: mô hình chu kỳ chạy 12 571 vector × 3 kênh và 2 400 bước vòng kín 3 kênh qua đúng trình
  tự thanh ghi của firmware: 0 mismatch, 12 thanh ghi làm việc khớp `vec_trace.csv`.
- **So sánh kiến trúc** (D17): thêm bộ nhân gần như không nhanh hơn vì đường găng là chuỗi cộng/so sánh.
- Đặc tả cho RTL: `docs/microarch.md`; vplan: `docs/vplan.md`. Hình: `results/plots/w4_*.png`.

Commit, gắn tag `w4-done`.

## Tuần 5 — việc của bạn

PowerShell, từ gốc repo (không cần activate venv):

```powershell
$env:PYTHONUTF8 = 1
$env:Path += ";D:\Git\usr\bin"                      # nếu dùng make
.venv\Scripts\python.exe model\gen_unit_vectors.py   # ~16 MB vector, không commit (.gitignore)
cd tb; vsim -c -do run_unit.do; cd ..
.venv\Scripts\python.exe model\parse_unit_log.py tb\transcript      # phải in "TẤT CẢ PASS"
cd fpga\qmul; quartus_sh --flow compile q_mul_synth; cd ..\..
.venv\Scripts\python.exe model\parse_quartus.py q_mul_synth          # DSP (REQ-03 ≤ 3), fmax
```

Kết quả cần có: `results/w5_unit_tests.csv` (3 testbench PASS, 0 mismatch, latency_err 0) và
`results/synth_q_mul_synth.csv`. Gửi hai file này để điền D19 và chọn độ trễ bộ nhân cuối cùng.
Commit, gắn tag `w5-done`.

## Báo cáo (Overleaf)

1. `python report/scripts/make_tables.py` (mỗi khi `results/` đổi): bảng ra `report/tables/`, hình ra `report/figures/`.
2. Nén thư mục `report/` thành zip, Overleaf → New Project → Upload Project; Menu → Compiler → **XeLaTeX**.
3. Không gõ tay số liệu vào `.tex`: sửa CSV/script rồi sinh lại bảng.

## Quy ước bất biến

- Golden Model Python là đặc tả chuẩn: C và RTL lệch 1 bit là lỗi.
- Làm tròn: `floor(x·2^k + 0.5)` ở mọi tầng — không dùng `round()` của Python.
- Thứ tự phép toán PID cố định như trong docstring `model/pid_float.py`; FSM phải theo đúng thứ tự này.
