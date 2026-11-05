# Vi kiến trúc PID Engine (Tuần 4)

> Đặc tả cho RTL Tuần 5–6. Mọi con số chu kỳ ở đây sinh từ mô hình `model/pid_arch.py`
> (`python model/pid_arch.py` → `results/w4_*.csv`, `results/plots/w4_*.png`); RTL phải cho cùng giá trị
> thanh ghi làm việc ở cùng chu kỳ và cùng `CYCLE_LAST`. Register map: `docs/regmap.md` (sinh từ `model/regmap.py`).

## 1. Tóm tắt

| Hạng mục | Chốt |
| --- | --- |
| Khối tính | 1 bộ nhân 32×32 có dấu (DSP, pipeline 2 tầng), 1 ALU cộng/trừ bão hòa, 1 khối so sánh/kẹp (CMP) |
| Lập lịch | Tuần tự từng kênh ROLL → PITCH → YAW, 12 chu kỳ / kênh, cùng một microcode cho cả 3 kênh |
| Thời gian tính (REQ-01) | **36 chu kỳ** cho 3 kênh (ngân sách 100), 12 chu kỳ cho 1 kênh; cố định, không phụ thuộc dữ liệu |
| Khớp bit (REQ-02) | Mô hình chu kỳ chạy qua MMIO: **0 mismatch** trên 12 571 vector × 3 kênh và 2 400 bước vòng kín 3 kênh đồng thời, kể cả 12 thanh ghi làm việc so với `vec_trace.csv` |
| Bus | `ready` luôn = 1 (không bao giờ stall CPU), `rdata` registered 1 chu kỳ; ghi khi BUSY bị bỏ + cờ `WERR` |
| Lưu trữ | Register file 3 kênh bằng flip-flop (không M10K), 12 + 2 thanh ghi làm việc dùng chung |

Hình: `results/plots/w4_datapath.png` (datapath), `w4_schedule.png` (lịch FSM), `w4_mmio_timing.png` (dạng sóng một
vòng điều khiển). Bản PDF cho báo cáo ở `docs/figures/`.

## 2. Datapath

```
          ┌──────────── pid_mmio (giải mã addr[7:0], CTRL/STATUS) ───────────┐
bus MEM ─▶│                                                                   │
          └──────┬────────────────────────────────────────────────────────────┘
                 ▼ ghi
   Register file 3 kênh ──▶ Mux A/B ──▶ MUL 32×32 (2 tầng) ──┐
   (cấu hình, SP/MEAS,        ▲   │──▶ ALU (+/− bão hòa)  ───┼──▶ Thanh ghi làm việc
    state, OUT, cờ)           │   └──▶ CMP / clamp        ───┘     e dy P t_i t_da t_db
            ▲                 └──────── toán hạng vòng lại ──────── D I_c pd v I_new u (+u_sum, frz)
            └──────────────────────── commit ở cạnh ghi u ─────────────────┘
```

### 2.1 Bộ nhân `q_mul` (rtl/pid/q_mul.v, Tuần 5)

| Tầng | Việc | Thanh ghi ra |
| --- | --- | --- |
| Phát (chu kỳ c) | Mux chọn `a`, `b` (32 bit có dấu) và `sh ∈ {16, 31}` | đầu vào DSP (thanh ghi vào của khối DSP) |
| 1 (c → c+1) | `p = a × b` (64 bit) | `p_q[63:0]`, `sh_q` |
| 2 (c+1 → c+2) | `r = (p + 2^(sh−1)) >>> sh`; bão hòa 32 bit; cờ `ovf` | `y_q[31:0]`, `ovf_q` |

- Kết quả dùng được ở chu kỳ `c + 2` (độ trễ `L_MUL = 2`), phát được 1 phép nhân mỗi chu kỳ.
- Luật tràn đúng như D5: sh = 16 → tràn khi bit [63:47] của `p + 2^15` không đồng nhất; sh = 31 → bit [63:62].
  Đã chứng minh trùng `fixed.q_mul` (`test_overflow_bit_rule_matches_q_mul`).
- Tổng hợp riêng `q_mul` ở Tuần 5 để đo số khối DSP thật (REQ-03 ≤ 3) và fmax. Nếu tầng 2 không đạt 50 MHz,
  tách thành 3 tầng: lịch chỉ dài thêm 1 chu kỳ / kênh (39 chu kỳ cho 3 kênh, bảng mục 4), không đổi kết quả
  (đã chạy toàn bộ vector với `L_MUL` = 1, 2, 3: 0 mismatch).

### 2.2 ALU và CMP (độ trễ 1, kết quả ghi ở cạnh cuối chu kỳ phát)

- **ALU**: `y = sat32(a ± b)`, cờ `ovf`. Mux nguồn đặc biệt cho `dy`: `FIRST ? 0 : D_SRC ? MEAS − Y_PREV : E_PREV − e`
  (khi FIRST, `dy = 0` và không bật OVF, giống Golden).
- **CMP**: hai bộ so sánh có dấu 32 bit dùng chung cho ba op:
  `frz = AW_EN ∧ ((v > OUT_MAX ∧ e > 0) ∨ (v < OUT_MIN ∧ e < 0))`;
  `I_new = frz ? I_STATE : clamp(I_c, I_MIN, I_MAX)`; `u = clamp(u_sum, OUT_MIN, OUT_MAX)`, `SAT = (u ≠ u_sum)`.

### 2.3 Thanh ghi làm việc

12 thanh ghi đúng thứ tự `TRACE_KEYS` của Golden (`e dy P t_i t_da t_db D I_c pd v I_new u`) cộng `u_sum` (32 bit) và
`frz` (1 bit), dùng chung cho 3 kênh vì kênh chạy tuần tự. Cờ OVF gom theo kênh (OR mọi op có bão hòa).
Giữ đủ 12 thanh ghi thay vì tái sử dụng để testbench so trực tiếp với `vec_trace.csv` (debug theo từng op).

### 2.4 Lưu trữ

| Nhóm | Số bit | Ghi chú |
| --- | --- | --- |
| Cấu hình + SP/MEAS (10 RW × 32 × 3 kênh) | 960 | Đọc song song bởi mux → flip-flop, không dùng M10K (M10K chỉ 1–2 cổng đọc) |
| State + đầu ra (OUT, I_STATE, D_STATE, Y_PREV, E_PREV, P_DBG × 32 × 3) | 576 | |
| Thanh ghi làm việc (14 × 32) + pipeline nhân (64 + 32) | ≈ 550 | |
| CTRL, STATUS, CYCLE_LAST, FSM | ≈ 60 | |
| **Tổng** | **≈ 2 150 register** | SoC hiện dùng 3 879 register, 7 % ALM (spec mục 1.4): còn dư nhiều |

## 3. FSM và lịch

FSM: `IDLE → RUN(k, s) → IDLE`, `k` = kênh đang tính, `s` = bước 0…11 trong microcode của kênh. Ở `s = 11` của
kênh `k`, `k` nhảy tới kênh được bật kế tiếp (bộ mã hóa ưu tiên trên `CH_EN`, bỏ kênh tắt không tốn chu kỳ);
hết kênh → `IDLE`, `BUSY ← 0`, `DONE ← 1`, `CYCLE_LAST ← số chu kỳ BUSY`.

**Microcode một kênh** (`results/w4_schedule.csv`, sinh bằng list scheduling có ràng buộc 1 MUL / 1 ALU / 1 CMP,
ưu tiên đường găng; `dy` phụ thuộc `e` để đúng cho cả D_SRC = 0):

| Bước s | MUL (kết quả ở s+2) | ALU (kết quả ở s+1) | CMP (kết quả ở s+1) |
| --- | --- | --- | --- |
| 0 | `t_da = KD_A·D_STATE >> 31` | `e = SP − MEAS` | |
| 1 | `P = KP·e >> 16` | `dy` | |
| 2 | `t_db = KD_B·dy >> 16` | | |
| 3 | `t_i = KI_TS·e >> 31` | | |
| 4 | | `D = t_da − t_db` | |
| 5 | | `I_c = I_STATE + t_i` | |
| 6 | | `pd = P + D` | |
| 7 | | `v = pd + I_c` | |
| 8 | | | `frz` |
| 9 | | | `I_new` |
| 10 | | `u_sum = pd + I_new` | |
| 11 | | | `u = clamp(u_sum)` → **commit** |

- Thứ tự cộng giữ đúng D4: `pd = P + D` rồi `v = pd + I_c`, `u_sum = pd + I_new` (cộng bão hòa không kết hợp).
  Thứ tự phát lệnh nhân (`t_da, P, t_db, t_i`) khác thứ tự liệt kê ở D4 nhưng không ảnh hưởng kết quả vì các phép
  nhân độc lập nhau.
- **Commit** ở cạnh cuối bước 11: `OUT ← u`, `I_STATE ← I_new`, `D_STATE ← D`, `Y_PREV ← MEAS`, `E_PREV ← e`,
  `P_DBG ← P`, `FIRST ← 0`, `SAT/AWF/OVF[k]`. Mọi lần đọc `I_STATE`, `D_STATE` trước đó đều thấy giá trị cũ,
  nên không cần thanh ghi bóng.
- Đường găng của một kênh: `e → dy → t_db (2) → D → pd → v → frz → I_new → u_sum → u` = 11 chu kỳ; ALU dùng chung
  thêm 1 chu kỳ (`I_c` chen giữa `D` và `pd`) → 12. Chuỗi cộng/so sánh nối tiếp chiếm 9/11 chu kỳ đường găng, nên
  thêm bộ nhân gần như không rút ngắn (mục 4).
- SP và MEAS đọc thẳng từ register file trong lúc tính: an toàn vì ghi trong lúc BUSY bị bỏ, không cần chốt đầu vào.

## 4. Đa chu kỳ so với song song (`results/w4_arch_compare.csv`)

| Kiến trúc | Bộ nhân 32×32 | ALU / CMP | L_MUL | 1 kênh | 3 kênh | REQ-01 | REQ-03 |
| --- | --- | --- | --- | --- | --- | --- | --- |
| A — tuần tự, 1 MUL (**chọn**) | 1 | 1 / 1 | 2 | 12 | **36** | đạt | đạt |
| A — như trên, nhân 1 tầng | 1 | 1 / 1 | 1 | 11 | 33 | đạt | đạt |
| A — như trên, nhân 3 tầng | 1 | 1 / 1 | 3 | 13 | 39 | đạt | đạt |
| B — gối kênh, 1 MUL | 1 | 1 / 1 | 2 | 12 | 25 | đạt | đạt |
| C — tuần tự, 4 MUL | 4 | 2 / 1 | 2 | 11 | 33 | đạt | **không** |
| D — 3 kênh song song | 12 | 6 / 3 | 2 | 11 | 11 | đạt | **không** |

- Song song hóa bộ nhân gần như vô ích: từ 1 lên 4 bộ nhân chỉ bớt 1 chu kỳ / kênh vì đường găng nằm ở chuỗi
  cộng/so sánh. 12 bộ nhân (D) giảm 36 → 11 chu kỳ nhưng tốn gấp 12 lần DSP cho mức tiết kiệm 25 chu kỳ = 0.5 µs
  mỗi ms (0.05 % thời gian), không đáng.
- B (gối kênh, cũng 1 MUL) nhanh hơn 30 % nhưng cần thanh ghi làm việc riêng cho từng kênh đang chạy (×2–3) và
  FSM điều khiển nhiều kênh cùng lúc. Mô hình B cũng khớp bit (0 mismatch), giữ làm phương án nếu cần cắt chu kỳ.
- Chọn A: logic điều khiển đơn giản nhất (một bộ đếm bước + một bộ đếm kênh), thời gian cố định, 36 chu kỳ còn
  dư 64 % ngân sách REQ-01.

## 5. Giao tiếp MMIO và trình tự firmware

Dạng sóng `results/plots/w4_mmio_timing.png` (một vòng thật của mô hình): ghi MEAS×3 → ghi CTRL.START → đọc
STATUS tới DONE → đọc OUT×3.

- START nhận ở cạnh lên của chu kỳ ghi CTRL; chu kỳ kế tiếp là bước 0, `BUSY = 1`.
- `DONE` lên ở cạnh cuối chu kỳ BUSY cuối cùng. Vì `rdata` registered, lần đọc STATUS phát ở chu kỳ BUSY cuối thấy
  `DONE = 0`, lần đọc kế tiếp thấy 1 (`test_read_is_registered_done_seen_one_read_later`).
- START khi một kênh được bật có CFG_ERR: không tính kênh nào, `DONE ← 1`, `START_ERR ← 1`, `CYCLE_LAST ← 0`
  (D11.3: phần cứng báo và không tính). START với `CH_EN = 0`: `DONE ← 1` ngay, 0 chu kỳ.
- `SOFT_RST` và `START` cùng một lần ghi: reset trước, tính sau (= `reset()` rồi `step()` của Golden).

**Ước tính chi phí CPU một vòng 1 kHz** (sẽ đo ở Tuần 9 bằng `cyc_cnt`): 3 `sw` MEAS + 1 `sw` CTRL + vòng chờ
DONE ≈ 36 chu kỳ + 3 `lw` OUT + chi phí lệnh ≈ 60–80 chu kỳ, tức ≈ 0.15 % CPU ở 50 MHz, dưới ngưỡng 1 % của REQ-05
(500 chu kỳ). Trong 36 chu kỳ BUSY firmware có thể làm việc khác thay vì chờ.

## 6. Ràng buộc cấu hình (firmware chịu trách nhiệm)

- `|D|max + I_MAX + OUT_MAX < 32768` (và đối xứng phía âm) để bão hòa của P không làm sai `u` (D5).
- `0 ≤ KI_TS, KD_A < 2^31` (Q1.31 không âm); `OUT_MIN ≤ OUT_MAX`, `I_MIN ≤ I_MAX` (vi phạm → CFG_ERR, phần cứng kiểm).
- Ghi cấu hình khi `BUSY = 0`; lần ghi trong lúc BUSY bị bỏ và bật `WERR`.

## 7. Phân rã module cho Tuần 5–6

| File | Nội dung | Kiểm bằng |
| --- | --- | --- |
| `rtl/pid/pid_regs.vh` | Offset + bit field (sinh từ `regmap.py`) | — |
| `rtl/pid/q_mul.v` | Mục 2.1 | `tb_q_mul.v`: ca biên `test_fixed.py` + ngẫu nhiên (F1) |
| `rtl/pid/sat_addsub.v` | ALU mục 2.2 | `tb_sat_add.v` (F2) |
| `rtl/pid/clamp_cmp.v` | CMP mục 2.2 | trong `tb_pid_core` (F3) |
| `rtl/pid/pid_core.v` | FSM + microcode mục 3, thanh ghi làm việc, commit (bypass `q_y` ở s4/s5, xem D19) | `tb_pid_core.v` + vector + trace (F4, F5) |
| `rtl/pid/pid_mmio.v` | Register file, giải mã, CTRL/STATUS, cổng slave `soc_top` | `tb_pid_mmio.v` (F6) |

Kế hoạch kiểm chứng chi tiết: `docs/vplan.md`.
