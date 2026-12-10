# Runbook: chạy trên board DE10-Standard (Tuần 10)

Mục tiêu trên silicon, cùng RTL và firmware đã kiểm trong ModelSim:

| Bước | Ảnh FPGA | Đo gì | Tiêu chí |
| --- | --- | --- | --- |
| B1 | `hil` | Đường UART: `uart_tool.py ping` | 20/20 PING, ID `0x50494410` |
| B2 | `hil` | HIL E1–E3 (`hil_host.py --backend fpga`) | REQ-07: 0 mismatch; REQ-06 qua E2, E3 |
| B3 | `f7` | `pid_test.c`: chu kỳ HW3 / HW1 trên silicon | `PIDTEST PASS`, HW3 = 69 như ModelSim |
| B4 | `bench` | SW baseline int64 / shift-add trên silicon | Trùng `w3_sw_baseline.csv` |
| B5 | — | So board với mô phỏng (`make board_compare`) | Mọi mục đã đo: TRÙNG |
| B0 | `f7`, `ledtest` | Không cần UART: LEDR báo PASS (f7); ID, số chu kỳ đọc từ LEDR (ledtest) | LEDR đúng bảng ở mục 4 |

Tất cả lệnh chạy ở thư mục gốc repo trong PowerShell, `py` = `.venv\Scripts\python.exe`.

## 0. Làm trước, khi chưa có board

1. Build sẵn 3 ảnh (mỗi ảnh một lần compile Quartus, vài phút):
   `py fpga\board.py build all` → `fpga\output_files\pid_uav_soc_{hil,f7,bench}.sof`, kèm slack setup (phải > 0).
   `fpga\firmware.hex` tự trả về firmware bring-up sau mỗi build.
2. Kiểm chính ảnh HIL sẽ nạp (115200 baud) trong ModelSim, 5 bước:
   ```
   Copy-Item fpga\output_files\firmware_hil.hex tb\firmware.hex -Force
   py hil\hil_host.py --backend sim --scenario E3a --steps 5 --sim-baud 434
   Copy-Item tb\firmware_bringup.hex tb\firmware.hex -Force
   ```
   Kỳ vọng `mismatch 0`, `BAUDDIV 434`. Kết quả ghi riêng (`results/w10_hil_sim_board_image.csv`), không đè Tuần 9.
3. Adapter USB-UART 3.3 V: `py hil\uart_tool.py list` để biết cổng COM, nối dây TX↔RX của chính adapter rồi
   `py hil\uart_tool.py loopback --port COMx` → `LOOPBACK PASS`.

## 1. Đấu dây và nguồn

- Nguồn 12 V, cáp mini-USB vào cổng USB-Blaster II. Driver USB-Blaster II nằm trong bản cài Quartus.
- Adapter (3.3 V, không dùng mức 5 V hay RS-232): adapter RX ← GPIO[0] (`UART_TXD`, PIN_W15), adapter TX → GPIO[1]
  (`UART_RXD`, PIN_AK2), GND ↔ GND. **Đối chiếu vị trí GPIO[0], GPIO[1], GND trên header với DE10-Standard User Manual
  trước khi cắm.** 115200 8N1.
- KEY[0] = reset (nhấn = reset). LEDR: HIL hiển thị số bước / 64 ở LEDR[8:0], LEDR[9] = có lỗi.

## 2. Nạp và chạy

```
jtagconfig                                   # phải thấy cáp và thiết bị 5CSXFC6D6 (thường ở vị trí 2, sau SOCVHPS)
py fpga\board.py program hil
py hil\uart_tool.py ping --port COMx         # B1
py hil\hil_host.py --backend fpga --port COMx --scenario E3a     # thử ngắn trước
py hil\hil_host.py --backend fpga --port COMx --scenario all     # B2, ~30 s
```
→ `hil/logs/*_fpga.csv`, `results/w10_hil_board.csv`, `results/plots/w10_hil_board.png`.

```
py fpga\board.py program f7
py hil\uart_tool.py capture --port COMx -o results\w10_board_f7.txt     # rồi bấm KEY[0]; dừng ở dòng END
py model\parse_hw_log.py results\w10_board_f7.txt --source board        # B3 → results/w10_board_hw_loop.csv
py fpga\board.py program bench
py hil\uart_tool.py capture --port COMx -o results\w10_board_bench.txt --timeout 120
py model\parse_bench_log.py results\w10_board_bench.txt --source board -o results\w10_board_sw_baseline.csv   # B4
py model\w10_board_compare.py                                           # B5 → results/w10_board_vs_sim.csv
```
Chạy B4 trước B3 nếu muốn bảng tăng tốc của B3 dùng baseline đo trên board (parser tự chọn khi file có sẵn).

## 3. Khi có sự cố

| Triệu chứng | Kiểm |
| --- | --- |
| `jtagconfig` không thấy cáp | Cáp mini-USB, nguồn board, driver USB-Blaster II trong Device Manager |
| `PING FAIL`, không có byte nào | TX/RX bị đảo; thiếu GND chung; sai cổng COM; ảnh không phải `hil`; board đang reset (KEY[0]) |
| Nhận byte rác | Baud sai (ảnh build với `-DHIL_BAUDDIV=8` là ảnh mô phỏng); adapter đang ở 5 V |
| `LỖI giao tiếp` giữa chừng | Dây lỏng, adapter bị rút; cổng đang mở trong PuTTY |
| `capture` ra một khúc chữ lặp mãi (vd. `ND`), kể cả khi rút dây | Adapter/driver phát lại buffer cũ (D26): đóng mọi chương trình mở cổng, rút cắm lại adapter, chạy `capture` trước rồi mới bấm KEY[0] |
| `mismatch` > 0 | Ghi lại `first_mismatch`, chạy lại cùng kịch bản; so với `--backend sim` ở bước 0.2 (ảnh có thể khác) |
| Chu kỳ F7 khác 69 | Timing (slack âm), hoặc ảnh không phải bản vừa build: `py fpga\board.py list` |

## 4. Khi chưa có adapter UART (B0)

Hai ảnh cho kết quả đọc thẳng trên LEDR. Đừng nạp `fpga\output_files\pid_uav_soc.sof`: đó chỉ là bản copy của lần
compile gần nhất (hil), không phải ảnh bring-up.

### 4.1 Ảnh `f7`: PASS/FAIL của PID Engine trên silicon

```
py fpga\board.py program f7
```
Sau vài ms firmware dừng và giữ LEDR: **LEDR0, 2, 4, 6, 8 sáng (0x155) = `PIDTEST PASS`**, LEDR1, 3, 5, 7, 9 sáng (0x2AA) =
`PIDTEST FAIL`, tắt hết = treo hoặc không thấy engine. Bấm KEY[0] để chạy lại. Chụp ảnh board làm bằng chứng. Kiểm này gồm:
64 bước vòng kín 3 trục so từng bit với tham chiếu, STATUS không lỗi, CYCLE_LAST = 36 / 12; không cho con số 69.

### 4.2 Ảnh `ledtest`: đọc số đo từ LEDR (sw/ledtest.c)

Kiểm trước trong ModelSim (khoảng 1 phút), rồi build ảnh (khoảng 11 phút):
```
make ledtest_sim                       # in bảng TRÙNG/SAI, kết thúc "LEDTEST (modelsim): ĐẠT"
make fw_restore
py fpga\board.py build ledtest
py fpga\board.py program ledtest
```
Firmware chạy lại các bài đo của F7 một lần lúc khởi động, rồi hiển thị theo công tắc SW[9:8]:

| SW[9:8] | LEDR |
| --- | --- |
| `00` (SW9, SW8 xuống) | SỐ ĐO: SW[3:0] chọn mục, SW4 chọn byte (xuống = byte thấp, lên = byte cao). LEDR[7:0] = byte; LEDR8 nhấp nháy 0.5 s (firmware còn sống); LEDR9 sáng = tổng lỗi bằng 0 |
| `01` | MẪU THỬ, chọn bằng SW[7:6]: `00` nhấp nháy 1 Hz, `01` chạy đèn, `10` sáng hết, `11` tắt hết |
| `1x` (SW9 lên) | LEDR theo SW (kiểm 10 công tắc và 10 LED) |

Các mục (SW3 SW2 SW1 SW0 đọc theo nhị phân; LEDR7…LEDR0 là byte thấp, SW4 lên đọc byte cao):

| Mục | Nội dung | Kỳ vọng | LEDR7…LEDR0 (byte thấp) |
| --- | --- | --- | --- |
| 0 | ID[15:0] | 0x4410 (byte cao 0x44) | `0001 0000` |
| 1 | ID[31:16] | 0x5049 (byte cao 0x50) | `0100 1001` |
| 2 | CYCLE_LAST 3 kênh | 36 | `0010 0100` |
| 3 | CYCLE_LAST 1 kênh | 12 | `0000 1100` |
| 4, 5 | HW3 nhỏ nhất, lớn nhất | 69 | `0100 0101` |
| 6, 7 | HW1 nhỏ nhất, lớn nhất | 26 | `0001 1010` |
| 8–11 | u sai HW3, u sai HW1, lỗi STATUS, CYCLE_LAST sai | 0 | `0000 0000` |
| 12 | overhead một cặp đọc bộ đếm | tham khảo | |
| 13 | số bước mỗi bài | 64 | `0100 0000` |
| 14 | tổng lỗi | 0 | `0000 0000` |
| 15 | mẫu đối chiếu 0xA55A | byte thấp 0x5A, byte cao 0xA5 | `0101 1010`; SW4 lên: `1010 0101` |

Mục 15 kiểm dây LEDR: nếu hai byte không ra đúng mẫu thì một LED hoặc một công tắc bị nhầm, đừng tin các mục còn lại.

Các bước kiểm, ghi mỗi bước PASS/FAIL và chụp ảnh:
1. Mọi SW xuống: LEDR9 sáng, LEDR8 nhấp nháy.
2. Đọc các mục 0–11, 13–15 theo bảng. Mục nào có hai byte thì lật SW4.
3. SW9 lên, lật từng công tắc: LEDR tương ứng sáng theo.
4. SW8 lên, SW9 xuống, SW7:6 = 00: bấm giờ 60 s, đếm 30 lần sáng (sai số người bấm khoảng 0.2 s, đủ phát hiện sai xung nhịp; không đo được ppm).
5. SW7:6 = 01: một LED chạy hết 10 vị trí; `10` sáng đủ 10 LED; `11` tắt hết.
6. Giữ KEY[0]: LEDR tắt; thả ra: firmware chạy lại và LEDR9 sáng.

Nhập số đã đọc để lưu bằng chứng (chỉ cần liệt kê mục đã đọc):
```
py model\w10_ledtest.py --set id_lo=0x4410 id_hi=0x5049 cyc3=36 cyc1=12 hw3_min=69 hw3_max=69 hw1_min=26 hw1_max=26 err3=0 err1=0 status_err=0 cyc_bad=0 n=64 total=0 magic=0xA55A
```
→ `results/w10_board_ledtest.csv` (nguồn `board-led`); thay số bằng giá trị thật đọc được. Khi đã có adapter UART, ảnh này cũng in dòng `LEDTEST,...`:
`py hil\uart_tool.py capture --port COMx -o results\w10_board_ledtest.txt` rồi `py model\w10_ledtest.py --log results\w10_board_ledtest.txt --source board-uart`.
