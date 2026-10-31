# Đặc tả hệ thống — Fixed-Point PID Flight Control Engine

> Tuần 1. Điền mọi ô `TODO` bằng số liệu đọc từ RTL/board của bạn. Mỗi con số vật lý phải có cột **Nguồn**.

## 1. Baseline audit SoC hiện có

### 1.1 Memory map hiện tại

| Vùng | Địa chỉ bắt đầu | Kích thước | File RTL giải mã | Ghi chú |
| --- | --- | --- | --- | --- |
| IMEM | TODO | TODO | TODO | Harvard hay unified? |
| DMEM | TODO | TODO | TODO | |
| UART | TODO | TODO | TODO | Có RX FIFO không? Bộ chia baud tính thế nào? |
| I2C | TODO | TODO | TODO | |
| GPIO | TODO | TODO | TODO | Chưa có → thêm ở Tuần 3 |
| CYC_CNT | (đề xuất) | 4 B | `rtl/periph/cyc_cnt.v` | Tuần 3 |
| **PID_BASE** | **(chọn vùng trống)** | **256 B** | `rtl/pid/pid_mmio.v` | Căn lề 256 B |

### 1.2 Giao thức bus dữ liệu (MEM stage ↔ ngoại vi)

| Câu hỏi | Trả lời (đọc từ RTL) |
| --- | --- |
| Tên các tín hiệu (addr, wdata, we, re, be/size, rdata, ready…) | TODO |
| Read là combinational (rdata trong cùng chu kỳ) hay registered (+1 chu kỳ)? | TODO |
| MEM stage có stall khi `ready = 0` không? | TODO |
| `sb`/`sh` xử lý thế nào (byte enable)? | TODO |
| Load-use hazard với load từ vùng MMIO có được stall đúng không? | TODO |
| Reset: đồng bộ hay bất đồng bộ, tích cực mức nào? | TODO |

### 1.3 Khả năng của lõi

| Hạng mục | Có / Không | Ghi chú |
| --- | --- | --- |
| Zicsr, `mcycle`/`rdcycle` | TODO | Không có → dùng `cyc_cnt.v` qua MMIO |
| Ngắt ngoài (`mie`, `mip`, `mtvec`) | TODO | Không có → polling (đã dự trù) |
| Trap khi gặp lệnh lạ (`mul`) | TODO | |

### 1.4 Board và kết quả tổng hợp gốc

| Hạng mục | Giá trị |
| --- | --- |
| Board / FPGA (họ, mã linh kiện) | TODO |
| Clock vào | TODO MHz |
| Số embedded multiplier 9-bit element có sẵn | TODO |
| SoC hiện tại: LE / register / memory bit | TODO |
| SoC hiện tại: fmax (Slow 85C) | TODO MHz |
| Phiên bản Quartus / ModelSim / riscv gcc | TODO |

## 2. Yêu cầu (REQ)

| ID | Yêu cầu | Mục tiêu | Cách đo | Tuần kiểm |
| --- | --- | --- | --- | --- |
| REQ-01 | Thời gian tính 3 kênh (không kể MMIO) | ≤ 100 chu kỳ | CYCLE_LAST + waveform | 6 |
| REQ-02 | Kết quả bit-exact với Golden Model | 0 mismatch | Regression ModelSim + firmware self-test | 6, 8 |
| REQ-03 | Tài nguyên nhân | 1 bộ nhân 32×32 (≤ 8 phần tử 9-bit) | Quartus fit report | 7 |
| REQ-04 | fmax toàn SoC sau tích hợp | ≥ TODO MHz | TimeQuest, mọi timing model | 8 |
| REQ-05 | CPU load PID @ 1 kHz | ≤ 1 % | Cycle counter end-to-end | 9 |
| REQ-06 | Anti-windup, chống D-kick, giới hạn ra cấu hình được | Có, qua thanh ghi | Test F4 + HIL E2, E3 | 6, 11 |
| REQ-07 | HIL vòng kín trùng bit với mô phỏng | 0 mismatch | `hil_host.py --backend fpga` vs `golden` | 10 |

## 3. Tham số plant (rate loop)

Các giá trị trong `model/plant.py` hiện là **giá trị giữ chỗ**. Thay bằng số có nguồn.

| Tham số | Roll | Pitch | Yaw | Đơn vị | Nguồn |
| --- | --- | --- | --- | --- | --- |
| J (moment quán tính) | TODO | TODO | TODO | kg·m² | |
| τ_m (lag motor/ESC) | TODO | TODO | TODO | s | |
| k_u (mô-men / đơn vị PWM) | TODO | TODO | TODO | N·m / unit | |
| Nhiễu gyro (RMS sau DLPF) | TODO | TODO | TODO | deg/s | Datasheet MPU-6050 |

## 4. Chỉ tiêu đáp ứng (đặt trước khi tune)

Đo với step nhỏ (roll/pitch 50 deg/s, yaw 30 deg/s) để vòng chạy trong vùng tuyến tính; thử bão hòa và windup để ở Tuần 3. Các con số khớp `TARGET` trong `model/run_w1_step.py` — sửa ở cả hai nơi.

| Chỉ tiêu | Roll / Pitch | Yaw |
| --- | --- | --- |
| Rise time 10–90 % | ≤ 60 ms | ≤ 120 ms |
| Overshoot | ≤ 10 % | ≤ 10 % |
| Settling time (±5 %) | ≤ 200 ms | ≤ 400 ms |
| Sai lệch xác lập | ≈ 0 (có tích phân) | ≈ 0 |
