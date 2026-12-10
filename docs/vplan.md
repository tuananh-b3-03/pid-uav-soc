# Kế hoạch kiểm chứng (vplan) — PID Engine

> Tuần 4. Mỗi tính năng (F) có: cách kích thích, tiêu chí đạt, nguồn kỳ vọng, tuần chạy. Nguồn kỳ vọng luôn là
> Golden Model v1.0 (`model/pid_fixed.py`) hoặc mô hình chu kỳ (`model/pid_arch.py`), không bao giờ là RTL tự so với
> chính nó. Các ca F6 đã có bản thực thi trên mô hình trong `model/test_pid_arch.py`; testbench Verilog chép lại kịch bản.

## Tính năng và tiêu chí

| ID | Tính năng | Kích thích | Tiêu chí đạt | Kỳ vọng từ | Tuần |
| --- | --- | --- | --- | --- | --- |
| F1 | `q_mul`: nhân, làm tròn half-up, dịch 16/31, bão hòa, cờ OVF | Ca biên `test_fixed.py` (0, ±1, 0x8000_0000², tie ±0x8000, ±MAX) + 100 000 cặp ngẫu nhiên mỗi shift | 0 mismatch giá trị và cờ; độ trễ đúng 2 chu kỳ, phát liên tiếp mỗi chu kỳ | `fixed.q_mul` | 5 |
| F2 | `sat_addsub`: cộng/trừ bão hòa, cờ OVF | Biên ±MAX, MIN − 1, MAX + 1 + ngẫu nhiên | 0 mismatch | `fixed.q_add/q_sub` | 5 |
| F3 | CMP: `frz`, clamp I, clamp u, SAT | Qua F4 (nhánh đã đếm ở D12) | Mỗi nhánh freeze e > 0 / e < 0, I kẹp trên / dưới, u kẹp trên / dưới ≥ 10 lần | trace Golden | 6 |
| F4 | `pid_core` 1 kênh: thứ tự a–d, FIRST, D_SRC 0/1, AW_EN 0/1, preset I | 12 571 vector `tb/vectors/` | OUT, I_STATE, D_STATE, P_DBG, FLAGS: 0 mismatch; 12 thanh ghi làm việc khớp `vec_trace.csv` ở bước commit | Golden (vector) | 6 |
| F5 | `pid_core` 3 kênh, CH_EN, lịch chu kỳ | Section `cl_roll/pitch/yaw` chạy đồng thời 3 kênh; CH_EN = mọi giá trị 0…7 | 0 mismatch; `CYCLE_LAST` = 12 × số kênh bật (36 cho 3 kênh); 12 thanh ghi làm việc (`TRACE_KEYS`) trùng `vec_trace.csv` tại chu kỳ commit (s11) của **từng kênh**; FSM đi đủ s = 0…11 liên tục, 12 chu kỳ busy mỗi kênh (D19) | `pid_arch.py` | 6 |
| F6 | `pid_mmio`: register map, reset, quyền RO/RW/W1/W1C, wstrb, ghi khi BUSY, CFG_ERR, SOFT_RST, DONE/BUSY, ID | Kịch bản = các test MMIO trong `test_pid_arch.py` | Từng test pass; đọc mọi thanh ghi sau reset = bảng `docs/regmap.md` | `regmap.py`, `pid_arch.py` | 6 |
| F7 | Tích hợp SoC: firmware ghi/đọc qua bus thật | `sw/pid_test.c` trên `tb_soc` với `PID_MMIO_PRESENT`: chạy 64 bước vòng kín 3 trục, tự so với `bench_vectors.h` | `selfcheck_err` = 0; không treo pipeline; đo chu kỳ end-to-end | Golden (qua header) |8 (ĐẠT: 64×3 khớp bit, STATUS sạch, 69 chu kỳ/vòng, D21); board: TRÙNG ModelSim, HW3 69 (D26) |
| F8 | Tổng hợp: tài nguyên và timing | Quartus build toàn SoC | REQ-03: ≤ 3 khối DSP; REQ-04: fmax ≥ 50 MHz mọi timing model; không latch, không cảnh báo multiple driver | Fitter / TimeQuest | 7–8 |
| F9 | HIL vòng kín | `hil_host.py --backend fpga` so `--backend golden`; trước khi có board: `--backend sim` (RTL SoC trong ModelSim, phát lại lock-step, D22) | REQ-07: 0 mismatch; REQ-06 qua E2 (AW_EN), E3 (D_SRC) | Golden (shadow từng bước) | 9 (sim: ĐẠT, 6 400 bước 0 mismatch, D22), 10 (board: chuẩn bị xong, chờ board, D23, `docs/board_runbook.md`); board: ĐẠT, 37 400 bước, 0 mismatch (D26) |
| F10 | Kiểm chứng mở rộng: gain đổi giữa chuyến bay, bay dài, nhiều plant | `hil_host.py` E4 (CFG_LIVE), E5 (30 s); `sweep_hil.py` 81 plant | 0 mismatch; chỉ tiêu mục 4 sau khi đổi gain (E4) và trên 81 plant; 0 OVF (E5) | Golden (shadow từng bước) | 11 (Golden: ĐẠT, D24; RTL E4 + 3 plant: ĐẠT, D24; board E1–E5 và 81 plant: ĐẠT, D26) |

## Ca biên bắt buộc của F6 (`tb_pid_mmio.v`)

1. Sau reset: CTRL = 0x0000_7770, STATUS = 0x0000_0070, ID = 0x5049_4410, mọi thanh ghi kênh = 0, ô dự trữ đọc 0.
2. Ghi thanh ghi RO (OUT, D_STATE, Y_PREV, P_DBG, E_PREV, ID) không đổi giá trị.
3. `wstrb` một byte trên KP; ghi CTRL chỉ byte 1 không kích hoạt START.
4. Ghi SP trong lúc BUSY → bị bỏ, `WERR` = 1; W1C xóa WERR và DONE.
5. `I_MIN > I_MAX` ở kênh 1: `CFG_ERR[1]` = 1 liên tục; START với CH_EN chứa kênh 1 → `START_ERR`, `DONE`, không
   kênh nào đổi state, `CYCLE_LAST` = 0; START chỉ kênh 0 → chạy, `CYCLE_LAST` = 12.
6. CH_EN = 0b101 → `CYCLE_LAST` = 24, kênh 1 giữ nguyên; CH_EN = 0 → DONE ngay, 0 chu kỳ.
7. SOFT_RST + START cùng một lần ghi = reset rồi tính; ghi I_STATE chỉ đổi I, không đổi D_STATE, FIRST.
8. Đọc STATUS ở chu kỳ BUSY cuối thấy DONE = 0, lần đọc sau thấy 1 (rdata registered).

## Độ phủ

- Nhánh dữ liệu: đếm từ `vec_trace.csv` (D12): freeze e > 0 / e < 0 = 3 174 / 3 208; I kẹp trên / dưới = 533 / 593;
  u bão hòa 9 793; OVF 7 237; FIRST 356.
- Trạng thái FSM: mọi (k, s) với k ∈ {0,1,2}, s ∈ 0…11, và mọi chuyển kênh với CH_EN 0…7 (F5).
- Thanh ghi: mọi offset trong cửa sổ được đọc và ghi ít nhất một lần (F6), gồm 0x10–0x3C dự trữ.
- ModelSim Starter không có code coverage đầy đủ: độ phủ trên được đếm bằng bộ đếm trong testbench và in ra transcript.

## Quy trình hồi quy

```
python model/gen_vectors.py          # khi Golden đổi
python model/pid_arch.py             # mô hình chu kỳ: 0 mismatch
python model/gen_core_vectors.py     # vec_wr.hex, vec_sec.hex cho tb_pid_core
cd tb && vsim -c -do run_pid.do      # (Tuần 6) F4–F6, in [PASS]/[FAIL] và số mismatch
python model/parse_pid_log.py tb/transcript   # -> results/w6_pid_tests.csv
```

Đột biến định kỳ (như D13): `python model/run_mutations.py` (hoặc `make mutate`) chạy baseline M0 + 6 đột biến, mỗi
đột biến một bản RTL sửa trong `tb/mut/<id>/`, kết quả ở `results/w6_mutations.csv`. Baseline phải PASS, mọi đột biến
phải bị ít nhất một testbench giết. Ghi kết quả vào báo cáo Chương 6.

| ID | Đột biến | Testbench dự kiến bắt |
| --- | --- | --- |
| M1 | `q_mul`: bỏ `+2^(sh−1)` (làm tròn) | `tb_pid_core` (out, work) |
| M2 | `pid_core`: đảo thứ tự cộng `pd`/`v` | `tb_pid_core` |
| M3 | `pid_core`: bỏ điều kiện `e > 0` của `frz` | `tb_pid_core` (flags, I) |
| M4 | `pid_core`: bỏ bypass `q_y` ở s4 | `tb_pid_core` |
| M5 | `pid_core`: OVF bỏ tràn của bộ nhân | `tb_pid_core` (flags) |
| M6 | `pid_mmio`: ghi khi BUSY không bật WERR | `tb_pid_mmio` (ca 4) |
