# Đặc tả hệ thống — Fixed-Point PID Flight Control Engine

> Tuần 1. Điền mọi ô `TODO` bằng số liệu đọc từ RTL/board của bạn. Mỗi con số vật lý phải có cột **Nguồn**.

## 1. Baseline audit SoC hiện có

SoC hiện tại: lõi RV32I 5 tầng viết mới (`rtl/core/`) + `rtl/soc_top.v`, wrapper board `fpga/de10_standard_top.v`.

### 1.1 Memory map hiện tại

| Vùng | Địa chỉ bắt đầu | Kích thước | File RTL giải mã | Ghi chú |
| --- | --- | --- | --- | --- |
| IMEM | 0x0000_0000 | 16 KB (4096 × 32) | `rtl/soc_top.v` (`sel_imem`), `rtl/periph/imem.v` | Harvard. ROM 2 cổng M10K: cổng fetch + cổng dữ liệu chỉ đọc (`.rodata`, ảnh nạp `.data`). Ghi bị bỏ qua |
| DMEM | 0x0001_0000 | 16 KB (4096 × 32) | `rtl/soc_top.v` (`sel_dmem`), `rtl/periph/dmem.v` | 4 bank 4096 × 8 trong M10K, có byte strobe. Stack top 0x0001_4000 |
| UART | 0x0002_0100 | 16 B (TXDATA, RXDATA, STATUS, BAUDDIV) | `rtl/soc_top.v` (`sel_uart`), `rtl/periph/uart.v` | Không có FIFO: 1 thanh ghi giữ TX + 1 byte RX (cờ overrun). BAUDDIV = số chu kỳ/bit, reset = round(50 MHz / 115200) = 434 |
| I2C | — | — | — | Chưa có trong SoC mới |
| GPIO | 0x0002_0140 | 8 B (GPIO_OUT, GPIO_IN) | `rtl/soc_top.v` (`sel_gpio`, khối GPIO inline) | 10 bit ra → LEDR, 10 bit vào ← SW (đồng bộ 2 FF) |
| CYC_CNT | 0x0002_0150 | 8 B (CYC_LO, CYC_HI) | `rtl/periph/cyc_cnt.v` | Đã có: bộ đếm 64 bit; đọc LO chụp HI; ghi LO = xóa |
| **PID_BASE** | **0x0002_0000** | **256 B** | `rtl/soc_top.v` (`sel_pid`) → `rtl/pid/pid_mmio.v` (module `pid_mmio`) | Căn lề 256 B. Bật bằng macro `PID_MMIO_PRESENT`; nếu không, 64 thanh ghi scratch trả lời |

Vùng không ánh xạ: ghi bị bỏ qua, đọc trả 0, không stall.

`soc_top` có tham số `IMEM_AW` (mặc định 12 = 16 KB, là cấu hình FPGA). `IMEM_AW = 13` (32 KB, `sw/link_sim32k.ld`) **chỉ dùng trong mô phỏng** để đo baseline soft-float vốn không vừa 16 KB (`make bench32k`); không đặt 13 trong Quartus.

### 1.2 Giao thức bus dữ liệu (MEM stage ↔ ngoại vi)

| Câu hỏi | Trả lời (đọc từ RTL) |
| --- | --- |
| Tên các tín hiệu (addr, wdata, we, re, be/size, rdata, ready…) | `dmem_addr[31:0]` (địa chỉ byte), `dmem_wdata[31:0]` (đã căn lane), `dmem_wstrb[3:0]`, `dmem_we`, `dmem_re`, `dmem_rdata[31:0]` (cả word), `dmem_ready`. Phía slave PID: `sel, we, re, addr[7:0], wdata, wstrb, rdata, ready` |
| Read là combinational (rdata trong cùng chu kỳ) hay registered (+1 chu kỳ)? | Registered (+1): `rdata` hợp lệ ở chu kỳ ngay sau cạnh clock chấp nhận yêu cầu (`DMEM_SYNC_READ = 1`). Mux đọc trong `soc_top` chọn theo `rsel_q` lưu tại cạnh chấp nhận |
| MEM stage có stall khi `ready = 0` không? | Có: `hazard_unit` đóng băng PC, IF/ID, ID/EX, EX/MEM và chèn bubble vào MEM/WB. Yêu cầu được giữ ổn định tới cạnh có `ready = 1`; ghi có hiệu lực tại cạnh đó. Hiện chỉ vùng PID được hạ `ready` |
| `sb`/`sh` xử lý thế nào (byte enable)? | Lõi tự căn dữ liệu: SB → `wdata = {4{byte}}`, `wstrb = 0001 << addr[1:0]`; SH → `wdata = {2{half}}`, `wstrb = 1100/0011` theo `addr[1]`. Load: lõi nhận cả word rồi tự chọn byte/half + mở rộng dấu ở WB. Truy cập lệch (misaligned) không trap |
| Load-use hazard với load từ vùng MMIO có được stall đúng không? | Có: phát hiện ở ID (load ở EX, lệnh phụ thuộc ở ID) → 1 bubble, không phân biệt vùng địa chỉ; nếu slave hạ `ready`, stall bộ nhớ được cộng thêm. Đã kiểm bằng regression ngẫu nhiên với `ready` ngẫu nhiên |
| Reset: đồng bộ hay bất đồng bộ, tích cực mức nào? | Tích cực mức thấp, assert bất đồng bộ / nhả đồng bộ (bộ đồng bộ 2 FF trong `soc_top`); mọi flip-flop dùng `always @(posedge clk or negedge rst_n)`. Trên board: KEY[0]. Sau reset có 1 chu kỳ chờ fetch |

### 1.3 Khả năng của lõi

| Hạng mục | Có / Không | Ghi chú |
| --- | --- | --- |
| Zicsr, `mcycle`/`rdcycle` | Không | Dùng `cyc_cnt.v` qua MMIO (0x0002_0150) |
| Ngắt ngoài (`mie`, `mip`, `mtvec`) | Không | Polling |
| Trap khi gặp lệnh lạ (`mul`) | Không | Lệnh lạ (gồm `mul`), FENCE, ECALL, EBREAK chạy như NOP, không báo lỗi. Firmware phải build `-march=rv32i` (nhân/chia qua libgcc) |
| Hazard / forwarding | Có | Forwarding EX/MEM, MEM/WB → EX; load-use 1 bubble; nhánh/nhảy giải quyết ở EX, phạt 2 chu kỳ khi nhảy |

### 1.4 Board và kết quả tổng hợp gốc

| Hạng mục | Giá trị |
| --- | --- |
| Board / FPGA (họ, mã linh kiện) | Terasic DE10-Standard, Cyclone V SX 5CSXFC6D6F31C6 |
| Clock vào | 50 MHz (CLOCK_50, PIN_AF14) |
| Số khối DSP có sẵn (Cyclone V) | 112 khối DSP độ chính xác biến đổi (Fitter: 0 / 112 đang dùng). Mỗi khối = 3 nhân 9×9, hoặc 2 nhân 18×19, hoặc 1 nhân 27×27; REQ-03 đo theo số khối DSP |
| SoC hiện tại: LE / register / memory bit | 2,811 / 41,910 ALM (7 %); 3,879 register; 262,144 / 5,662,720 bit (32 / 553 M10K); 0 DSP; 27 / 499 pin |
| SoC hiện tại: fmax (Slow 85C) | 63.35 MHz (Slow 1100mV 85C, CLOCK_50 ràng buộc 20 ns) |
| Phiên bản Quartus / ModelSim / riscv gcc | Quartus Prime Lite 25.1std.0 Build 1129 / ModelSim - Intel FPGA Starter Edition 2020.1 (`modelsim_ase`) / xPack riscv-none-elf-gcc 15.2.0-1 |

## 2. Yêu cầu (REQ)

| ID | Yêu cầu | Mục tiêu | Cách đo | Tuần kiểm |
| --- | --- | --- | --- | --- |
| REQ-01 | Thời gian tính 3 kênh (không kể MMIO) | ≤ 100 chu kỳ (mô hình kiến trúc Tuần 4: 36) | CYCLE_LAST + waveform | 6 |
| REQ-02 | Kết quả bit-exact với Golden Model | 0 mismatch | Regression ModelSim + firmware self-test | 6, 8 |
| REQ-03 | Tài nguyên nhân | 1 bộ nhân 32×32 dùng chung, ≤ 3 khối DSP Cyclone V | Quartus Fitter: Total DSP Blocks | 7 |
| REQ-04 | fmax toàn SoC sau tích hợp | ≥ 50 MHz (CLOCK_50; baseline 63.35 MHz) | TimeQuest, mọi timing model | 8 |
| REQ-05 | CPU load PID @ 1 kHz | ≤ 1 % | Cycle counter end-to-end | 8 (đo: 0.138 %, D21) |
| REQ-06 | Anti-windup, chống D-kick, giới hạn ra cấu hình được | Có, qua thanh ghi | Test F4 + HIL E2, E3 | 6, 11 |
| REQ-07 | HIL vòng kín trùng bit với mô phỏng | 0 mismatch | `hil_host.py --backend fpga` vs `golden` | 9 trên RTL (đạt, D22), 10 trên board |

## 3. Plant tham chiếu (rate loop)

PID engine **không phụ thuộc plant**: gain là thanh ghi ghi lúc chạy, cùng phần cứng dùng cho mọi khung drone. Plant dưới đây là **giả định để kiểm chứng** (chọn gain demo, kiểm dải fixed-point, đóng vòng kín cho mục 4, REQ-06, REQ-07), **không phải số đo** của một drone cụ thể.

**Khung tham chiếu:** quad 3DR Iris trong PX4 SITL Gazebo — [`PX4/PX4-SITL_gazebo-classic`](https://github.com/PX4/PX4-SITL_gazebo-classic), file `models/iris/iris.sdf.jinja` (commit `ab7dbc5`). Khối lượng 1.535 kg (base 1.5 + IMU 0.015 + 4 rotor × 0.005). Mọi tham số lấy từ cùng một model.

| Tham số | Roll | Pitch | Yaw | Đơn vị | Nguồn |
| --- | --- | --- | --- | --- | --- |
| J (moment quán tính) | 0.029125 | 0.029125 | 0.055225 | kg·m² | `iris.sdf.jinja`: `ixx`, `iyy`, `izz` của `base_link` |
| τ_m (lag motor/ESC) | 0.025 | 0.025 | 0.025 | s | `timeConstantDown` = 0.025 (`timeConstantUp` = 0.0125); lấy giá trị chậm hơn cho bảo thủ |
| k_u (mô-men / đơn vị PWM) | 7.877e-3 | 4.876e-3 | 2.251e-3 | N·m / µs | Suy ra, xem bên dưới |
| Nhiễu gyro (RMS sau DLPF) | 0.05 | 0.05 | 0.05 | deg/s | Datasheet MPU-6050: Total RMS Noise, DLPF 100 Hz (cận dưới; khi motor quay nhiễu rung lớn hơn) |

**Cách suy ra k_u** (tuyến tính hóa quanh hover):
- `motorConstant` k_F = 5.84e-6 N/(rad/s)², `momentConstant` k_M = 0.06 m, `input_scaling` = 1000 → toàn dải PWM 1000 µs ↔ 0…1000 rad/s (1 rad/s per µs).
- F_hover = m·g/4 = 3.765 N → ω_hover = √(F_hover/k_F) = 802.9 rad/s → dF/du = 2·k_F·ω_hover = 9.378e-3 N/µs mỗi motor.
- Vị trí rotor (x, y) = (±0.13, ±0.22) và (±0.13, ±0.20) m. Giả định mixer cộng ±u µs vào PWM của mỗi motor:
  roll k_u = Σ|y_i|·dF/du = 0.84·dF/du; pitch k_u = Σ|x_i|·dF/du = 0.52·dF/du; yaw k_u = 4·k_M·dF/du.
- Nếu mixer của firmware chia u khác (ví dụ u/4 mỗi motor), k_u đổi theo cùng hệ số; gain tune lại tương ứng.

**Quét plant** (`python model/sweep_plant.py --retune`, kết quả `results/sweep_plant.csv`): J, τ_m, k_u mỗi tham số × {0.5, 1.0, 1.5} → 27 plant/trục, 81 plant tổng.

| Kết quả | Roll | Pitch | Yaw |
| --- | --- | --- | --- |
| Đạt mục 4 với gain danh định | 18/27 | 19/27 | 15/27 |
| Đạt mục 4 sau khi chỉ tune lại gain | 27/27 | 27/27 | 27/27 |
| Dải Kp cần dùng | 3.10 – 11.43 | 6.79 – 14.84 | 11.19 – 29.91 |
| Dải Ki (1/s) | 6.2 – 22.9 | 13.6 – 29.7 | 22.4 – 93.6 |
| Dải Kd (s) | 0 – 0.229 | 0 – 0.297 | 0 – 0.598 |

- Không plant nào mất ổn định với gain danh định; các ca FAIL chậm hơn hoặc vọt lố quá ngưỡng (chủ yếu k_u × 0.5, J × 1.5).
- Dải tín hiệu lớn nhất trên mọi plant: |e| ≤ 50, |P| ≤ 897, |I| ≤ 74, |D| ≤ 295, |u| ≤ 500 → Q16.16 (±32768) dư ≈ 37 lần. Ki·Ts lớn nhất = 0.094 < 1 → vừa Q1.31.

**Gain danh định** (`GAINS` trong `model/run_w1_step.py`, Tf = 8 ms): roll Kp 5.2 / Ki 10.4 / Kd 0.078; pitch Kp 8.8 / Ki 17.6 / Kd 0.13; yaw Kp 18.3 / Ki 36.6 / Kd 0.27. Không lấy bộ Kp nhỏ nhất của `tune_w1.py` (OS ≈ 9.9 %, sát ngưỡng) mà lấy bộ dư biên cả ba chỉ tiêu.

## 4. Chỉ tiêu đáp ứng (đặt trước khi tune)

Đo với step nhỏ (roll/pitch 50 deg/s, yaw 30 deg/s) để vòng chạy trong vùng tuyến tính; thử bão hòa và windup để ở Tuần 3. Các con số khớp `TARGET` trong `model/run_w1_step.py` — sửa ở cả hai nơi.

Áp dụng cho **plant tham chiếu** ở mục 3. Kết quả với gain danh định (`python model/run_w1_step.py`, có nhiễu gyro): roll rise 35 ms / OS 4.5 % / settle 49 ms; pitch 33 ms / 4.4 % / 48 ms; yaw 52 ms / 5.5 % / 208 ms — cả 3 trục PASS.

| Chỉ tiêu | Roll / Pitch | Yaw |
| --- | --- | --- |
| Rise time 10–90 % | ≤ 60 ms | ≤ 120 ms |
| Overshoot | ≤ 10 % | ≤ 10 % |
| Settling time (±5 %) | ≤ 200 ms | ≤ 400 ms |
| Sai lệch xác lập | ≈ 0 (có tích phân) | ≈ 0 |

## 5. Lập luận cho PID accelerator (Chương 1 báo cáo)

**Giả thuyết Tuần 1:** RV32I không có M-extension, nên `(int64_t)a*b` biên dịch thành lời gọi `__muldi3` của libgcc
(vòng lặp shift-add), mỗi phép nhân Q16.16 tốn cỡ hàng trăm chu kỳ.

**Số đo Tuần 3** (`results/w3_sw_baseline.csv`, ModelSim, lõi RV32I của dự án, bộ nhớ lý tưởng, 64 bước vòng kín,
`selfcheck_err` = 0, quy đổi ở 50 MHz):

| Biến thể | 1 phép nhân Q16.16 (min / mean / max) | PID 1 kênh (mean / max) | PID 3 kênh (mean / max) | Tải CPU @ 1 kHz (max) |
| --- | --- | --- | --- | --- |
| Q16.16 qua int64 (`__muldi3`) | 52 / 260 / 780 | 1620 / 3366 | 4881 / 10 131 | 20.3 % |
| Q16.16, nhân shift-add viết tay | 11 / 168 / 384 | 1084 / 1889 | 3316 / 5719 | 11.4 % |
| float soft-float (`__mulsf3`, `__addsf3`; IMEM 32 KB, chỉ mô phỏng) | — | 2463 / 3272 | 7276 / 9668 | 19.3 % |

Giả thuyết được xác nhận: một phép nhân tốn trung bình 260 chu kỳ. REQ-05 cho phép ≤ 500 chu kỳ mỗi vòng 1 kHz
(1 %, kể cả MMIO), còn PID phần mềm 3 kênh cần tới 10 131 chu kỳ ở ca xấu nhất, tức **gấp khoảng 20 lần** ngân sách.
Thời gian còn phụ thuộc dữ liệu (max gấp 2–3 lần min), gây jitter cho vòng điều khiển. Soft-float chậm hơn int64 ở
trung bình (7276 so với 4881 chu kỳ cho 3 kênh) nhưng ổn định hơn ở ca xấu nhất (9668 so với 10 131), và cần thêm
~6 KB code: firmware float vượt IMEM 16 KB, nên không phải phương án thực tế trên SoC này.

**Ba phương án:**

| | Giữ PID phần mềm | Thêm M-extension (`mul`, `mulh`) vào lõi | PID accelerator MMIO (đề tài) |
| --- | --- | --- | --- |
| Chu kỳ CPU / vòng 3 kênh | 10 131 int64, 9668 float (đo) | ước lượng ~450 (chưa đo): mỗi q_mul còn ~12–15 lệnh cho ghép 64 bit, làm tròn, bão hòa | ≤ 100 chu kỳ tính (REQ-01) + vài chục chu kỳ MMIO; CPU rảnh trong lúc tính |
| Tải CPU @ 1 kHz | 19–20 % | ~1 %, sát ngưỡng REQ-05 | < 1 % (REQ-05) |
| Thời gian xác định | Không (phụ thuộc dữ liệu) | Gần như có | Có (FSM cố định) |
| Khớp bit với Golden | Phụ thuộc compiler và code C | Phụ thuộc compiler và code C | Bảo đảm bằng phần cứng, kiểm bằng vector (REQ-02) |
| Tác động lên lõi | Không | Sửa EX stage, có thể hạ fmax, đổi `-march=rv32im` | Không sửa lõi; thêm 1 slave trên bus |
| Lợi ích chung | — | Mọi phép nhân của mọi chương trình | Chỉ PID |

**Kết luận:** M-extension là phương án hợp lý nếu mục tiêu là tăng tốc tổng quát, nhưng vẫn để CPU chạy toàn bộ
vòng PID và bão hòa trong phần mềm. Accelerator đạt REQ-01/05 với dư địa, thời gian xác định và khớp bit theo
thiết kế, nên được chọn. Phương án M-extension được trình bày như so sánh, và có thể đo ở mục future work.

## 6. Vi kiến trúc và register map (Tuần 4)

- Register map: `docs/regmap.md`, sinh từ `model/regmap.py` cùng `sw/pid_regs.h` và `rtl/pid/pid_regs.vh` (D14).
  Cửa sổ 0x0002_0000: khối chung 0x00–0x3F, kênh k ở `0x40·(k+1)`, 16 word mỗi kênh, E_PREV ở +0x3C.
- Vi kiến trúc: `docs/microarch.md` — 1 bộ nhân 32×32 pipeline 2 tầng, 1 ALU, 1 CMP, tuần tự từng kênh,
  12 chu kỳ/kênh, **36 chu kỳ cho 3 kênh** (REQ-01); ngữ nghĩa MMIO ở D15.
- Ràng buộc cấu hình (firmware chịu trách nhiệm, phần cứng không kiểm): `|D|max + I_MAX + OUT_MAX < 32768` và đối
  xứng phía âm (D5); `0 ≤ KI_TS, KD_A < 2^31`. `OUT_MIN > OUT_MAX` hoặc `I_MIN > I_MAX` → CFG_ERR, phần cứng từ chối START.
- Kế hoạch kiểm chứng F1–F9: `docs/vplan.md`.
