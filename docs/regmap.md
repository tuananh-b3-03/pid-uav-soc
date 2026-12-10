<!-- SINH TỰ ĐỘNG bởi model/regmap.py — không sửa tay; sửa regmap.py rồi chạy lại -->
# Register map — PID Engine

Cửa sổ 256 B tại `PID_BASE` = `0x0002_0000`. Truy cập theo word (`lw`/`sw`); `wstrb` được tôn trọng trên mọi thanh ghi RW, và bit W1/W1C chỉ có tác dụng khi byte chứa nó được ghi. Bus: `ready` luôn = 1, `rdata` hợp lệ ở chu kỳ sau cạnh nhận (registered, giống DMEM).

Quy tắc chung:
- **Ghi trong lúc `STATUS.BUSY` = 1 bị bỏ** (mọi thanh ghi, kể cả CTRL/STATUS) và bật `STATUS.WERR`. Đọc luôn được.
- Ô dự trữ và bit dự trữ: đọc 0, ghi bị bỏ (không bật WERR khi rảnh).
- Reset (`rst_n`): mọi thanh ghi về giá trị reset ở bảng dưới; hệ số = 0, giới hạn = 0 (OUT = 0, không CFG_ERR).
- Ràng buộc cấu hình (firmware chịu trách nhiệm, phần cứng không kiểm): `|D|max + I_MAX + OUT_MAX < 32768` và tương tự phía âm (D5), `0 ≤ KI_TS, KD_A < 2^31` (Q1.31 không âm).

## Khối chung (0x00–0x3F)

| Offset | Tên | Quyền | Reset | Mô tả |
| --- | --- | --- | --- | --- |
| `0x00` | **CTRL** | RW | `0x0000_7770` | Điều khiển chung |
| `0x04` | **STATUS** | hỗn hợp | `0x0000_0070` | Trạng thái và cờ |
| `0x08` | **CYCLE_LAST** | RO | `0x0000_0000` | Số chu kỳ BUSY = 1 của lần tính gần nhất (REQ-01) |
| `0x0C` | **ID** | RO | `0x5049_4411` | Hằng 0x5049_4411: "PID" + phiên bản Golden 1.1 |
| `0x20` | **EXT_CTRL** | RW | `0x0000_0000` | Điều khiển mở rộng v1.1 |
| `0x24` | **FF0** | RW | `0x0000_0000` | Feedforward kênh 0 (ROLL); ghi mỗi bước như SP, không qua shadow |
| `0x28` | **FF1** | RW | `0x0000_0000` | Feedforward kênh 1 (PITCH) |
| `0x2C` | **FF2** | RW | `0x0000_0000` | Feedforward kênh 2 (YAW) |
| `0x30` | **EXT_STATUS** | RO | `0x0000_0000` | Trạng thái mở rộng v1.1 |
| `0x10`–`0x1C` | — | — | `0` | Dự trữ |
| `0x34`–`0x3C` | — | — | `0` | Dự trữ |

### CTRL (`0x00`)

| Bit | Trường | Quyền | Reset | Mô tả |
| --- | --- | --- | --- | --- |
| 0 | START | W1 (tự xóa, đọc 0) | 0 | Ghi 1: bắt đầu tính các kênh có CH_EN = 1 (theo thứ tự ROLL→PITCH→YAW). Bị từ chối nếu một kênh được bật có CFG_ERR (xem STATUS.START_ERR) |
| 1 | SOFT_RST | W1 (tự xóa, đọc 0) | 0 | Ghi 1: với mỗi kênh có CH_EN = 1: I_STATE, D_STATE, Y_PREV, E_PREV ← 0, FIRST ← 1. Thực hiện trước START nếu cùng một lần ghi |
| 6:4 | CH_EN | RW | 0b111 | Bit k bật kênh k cho START và SOFT_RST. Lần ghi mang START/SOFT_RST dùng CH_EN mới ghi |
| 10:8 | AW_EN | RW | 0b111 | Bit k: bật anti-windup clamping cho kênh k (D9). AW_EN = 0 vẫn kẹp I trong [I_MIN, I_MAX] (D11.4) |
| 14:12 | D_SRC | RW | 0b111 | Bit k: 1 = khâu D trên measurement (mặc định, D10), 0 = trên error |
| còn lại | — | — | 0 | Dự trữ |

### STATUS (`0x04`)

| Bit | Trường | Quyền | Reset | Mô tả |
| --- | --- | --- | --- | --- |
| 0 | BUSY | RO | 0 | 1 trong lúc FSM đang tính |
| 1 | DONE | W1C | 0 | Lên 1 khi lần tính kết thúc (hoặc START bị từ chối). Xóa khi START được nhận hoặc ghi 1 |
| 2 | START_ERR | W1C | 0 | Dính: START gần nhất bị từ chối vì CFG_ERR của một kênh được bật; không kênh nào được tính, state không đổi |
| 3 | WERR | W1C | 0 | Dính: có lần ghi vào cửa sổ PID trong lúc BUSY; lần ghi đó bị bỏ |
| 6:4 | FIRST | RO | 0b111 | Bit k: kênh k chưa tính lần nào kể từ SOFT_RST (dy = 0) |
| 10:8 | SAT | RO | 0b000 | Bit k: OUT của lần tính gần nhất của kênh k bị kẹp |
| 14:12 | AWF | RO | 0b000 | Bit k: lần tính gần nhất của kênh k đóng băng tích phân |
| 18:16 | OVF | RO | 0b000 | Bit k: có phép toán bão hòa trong lần tính gần nhất của kênh k (chẩn đoán, D5) |
| 22:20 | CFG_ERR | RO | 0b000 | Bit k (tổ hợp, cập nhật liên tục): OUT_MIN > OUT_MAX hoặc I_MIN > I_MAX ở kênh k |
| còn lại | — | — | 0 | Dự trữ |

### EXT_CTRL (`0x20`)

| Bit | Trường | Quyền | Reset | Mô tả |
| --- | --- | --- | --- | --- |
| 0 | BANK | RW | 0 | 0: 16 word mỗi kênh là bank 0 (v1.0); 1: bank 1 (BETA, SLEW_R, U_PREV) |
| 1 | SHADOW_EN | RW | 0 | 1: ghi hệ số (KP…I_MIN, BETA, SLEW_R) vào bản shadow, đọc trả shadow; bản đang dùng chỉ đổi khi COMMIT. 0: ghi vào cả hai (như v1.0) |
| 2 | COMMIT | W1 (tự xóa, đọc 0) | 0 | Ghi 1: chép shadow → bản đang dùng (cả 3 kênh, nguyên tử). Được nhận cả khi BUSY (ngoại lệ D15, không bật WERR): khi đó chờ tới cuối lần tính (EXT_STATUS.PEND) |
| 6:4 | SPW_EN | RW | 0b000 | Bit k: setpoint weighting kênh k, P = KP·(BETA·SP − MEAS) |
| 10:8 | FF_EN | RW | 0b000 | Bit k: cộng FFk vào P + D trước anti-windup và kẹp |
| 14:12 | SLEW_EN | RW | 0b000 | Bit k: giới hạn |OUT − U_PREV| ≤ SLEW_R (bỏ qua ở lần FIRST) |
| còn lại | — | — | 0 | Dự trữ |

### EXT_STATUS (`0x30`)

| Bit | Trường | Quyền | Reset | Mô tả |
| --- | --- | --- | --- | --- |
| 2:0 | SLW | RO | 0b000 | Bit k: lần tính gần nhất của kênh k bị slew limiter cắt |
| 4 | PEND | RO | 0 | 1: có COMMIT đang chờ lần tính hiện tại kết thúc |
| còn lại | — | — | 0 | Dự trữ |

## Một kênh (16 word)

Địa chỉ = `PID_BASE + 0x40·(k+1) + offset`, k = 0 ROLL, 1 PITCH, 2 YAW.

| Offset | ROLL (k=0) | PITCH (k=1) | YAW (k=2) | Tên | Quyền | Định dạng | Mô tả |
| --- | --- | --- | --- | --- | --- | --- | --- |
| +0x00 | `0x40` | `0x80` | `0xC0` | **KP** | RW | Q16.16 | Kp |
| +0x04 | `0x44` | `0x84` | `0xC4` | **KI_TS** | RW | Q1.31 | Ki·Ts, miền [0, 1) |
| +0x08 | `0x48` | `0x88` | `0xC8` | **KD_A** | RW | Q1.31 | a_d = Tf/(Tf+Ts), miền [0, 1) |
| +0x0C | `0x4C` | `0x8C` | `0xCC` | **KD_B** | RW | Q16.16 | b_d = Kd/(Tf+Ts) |
| +0x10 | `0x50` | `0x90` | `0xD0` | **OUT_MAX** | RW | Q16.16 | Giới hạn trên của OUT (U_max) |
| +0x14 | `0x54` | `0x94` | `0xD4` | **OUT_MIN** | RW | Q16.16 | Giới hạn dưới của OUT (U_min) |
| +0x18 | `0x58` | `0x98` | `0xD8` | **I_MAX** | RW | Q16.16 | Giới hạn trên của tích phân |
| +0x1C | `0x5C` | `0x9C` | `0xDC` | **I_MIN** | RW | Q16.16 | Giới hạn dưới của tích phân |
| +0x20 | `0x60` | `0xA0` | `0xE0` | **SP** | RW | Q16.16 | Setpoint r |
| +0x24 | `0x64` | `0xA4` | `0xE4` | **MEAS** | RW | Q16.16 | Measurement y |
| +0x28 | `0x68` | `0xA8` | `0xE8` | **OUT** | RO | Q16.16 | Đầu ra u của lần tính gần nhất |
| +0x2C | `0x6C` | `0xAC` | `0xEC` | **I_STATE** | RW | Q16.16 | Tích phân I. Ghi = preset (bumpless): chỉ đổi I, không xóa D hay FIRST (D11.1) |
| +0x30 | `0x70` | `0xB0` | `0xF0` | **D_STATE** | RO | Q16.16 | Khâu D đã lọc (D_prev của lần sau) |
| +0x34 | `0x74` | `0xB4` | `0xF4` | **Y_PREV** | RO | Q16.16 | y của lần tính trước |
| +0x38 | `0x78` | `0xB8` | `0xF8` | **P_DBG** | RO | Q16.16 | Khâu P của lần tính gần nhất (debug, so vector) |
| +0x3C | `0x7C` | `0xBC` | `0xFC` | **E_PREV** | RO | Q16.16 | e của lần tính trước (dùng khi D_SRC = 0) |

## Bank 1 của một kênh (v1.1, `EXT_CTRL.BANK` = 1)

Cùng địa chỉ kênh; các word không liệt kê đọc 0, ghi bị bỏ. BETA và SLEW_R nằm trong bộ shadow + COMMIT cùng KP, KI_TS, KD_A, KD_B, OUT_MAX, OUT_MIN, I_MAX, I_MIN.

| Offset | ROLL (k=0) | PITCH (k=1) | YAW (k=2) | Tên | Quyền | Định dạng | Reset | Mô tả |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| +0x00 | `0x40` | `0x80` | `0xC0` | **BETA** | RW | Q16.16 | `0x0001_0000` | Trọng số setpoint β của khâu P (shadow) |
| +0x04 | `0x44` | `0x84` | `0xC4` | **SLEW_R** | RW | Q16.16 | `0x0000_0000` | Bước đổi tối đa của OUT mỗi lần tính, ≥ 0 (< 0 khi SLEW_EN → CFG_ERR) (shadow) |
| +0x08 | `0x48` | `0x88` | `0xC8` | **U_PREV** | RW | Q16.16 | `0x0000_0000` | OUT của lần tính trước (state). Ghi = preset; SOFT_RST xóa về 0 |

## Cập nhật gain nguyên tử (v1.1)

```c
PID_EXT_CTRL |= PID_EXT_CTRL_SHADOW_EN;          // một lần lúc khởi động
PID_KP(0) = kp; PID_KI_TS(0) = ki; /* ... */     // ghi vào shadow, bản đang dùng không đổi
PID_EXT_CTRL |= PID_EXT_CTRL_COMMIT;             // cả bộ đổi cùng lúc, kể cả khi đang BUSY (chờ)
```

## Trình tự firmware mỗi vòng 1 kHz

```c
PID_MEAS(0) = y_roll; PID_MEAS(1) = y_pitch; PID_MEAS(2) = y_yaw;   // SP chỉ ghi khi đổi
PID_CTRL    = PID_CTRL_START | PID_CTRL_CH_EN_ALL | aw_dsrc_bits;
while (!(PID_STATUS & PID_STATUS_DONE)) { }                         // hoặc làm việc khác
u_roll = PID_OUT(0); u_pitch = PID_OUT(1); u_yaw = PID_OUT(2);
```
