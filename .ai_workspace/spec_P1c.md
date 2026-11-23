# SPEC P1c — phần mềm PID v1.1: C reference khớp bit Golden v1.1 + driver phần cứng

Tác giả: Opus (Architect). Người thực thi: Antigravity CLI (`agy`). Ngày: 2026-11-24. Lần thử: 1/3.
Đã khóa (KHÔNG sửa): Golden v1.1 `model/pid_fixed.py` (PidExt: SPW / FF / SLEW, đọc docstring đầu file và hàm
`PidFixedChannel.step`), register map `docs/regmap.md` + `sw/pid_regs.h` (sinh sẵn), vector `tb/vectors/vec_*` (v1.0)
và `tb/vectors/vecx_*` (v1.1, định dạng ở `tb/vectors/vecx_meta.txt` và `model/gen_vectors.py` lớp VecXWriter).
Song song: một worker khác đang sửa `rtl/` — việc này CHỈ ở `sw/`.

## 1. Files được phép sửa
- `sw/pid_sw.h`
- `sw/pid_sw.c`
- `sw/test_host.c`
- `sw/pid_hw.h`
- `.ai_workspace/worker_report.md` (BẮT BUỘC; dán NGUYÊN VĂN output của các lệnh mục 5)

## 1b. Files CẤM sửa
- Mọi file khác (`sw/q16.h`, `sw/pid_regs.h`, `sw/` khác, `rtl/`, `tb/`, `model/`, `docs/`, `scripts/`, `hil/`,
  `report/`, `results/`, `asic/`, `.claude/`, `CLAUDE.md`, `progress.txt`, `.ai_workspace/spec*.md`).

## 1c. File sinh tự động (không sửa tay) — lệnh build/chạy host test
- `sw/build_host/th.exe` `gcc -O2 -Wall -Wextra -Werror -std=c99 -o build_host/th.exe test_host.c pid_sw.c`
- `sw/build_host/th0.exe` `gcc -O0 -Wall -Wextra -Werror -std=c99 -fsanitize=undefined -fno-sanitize-recover=all -o build_host/th0.exe test_host.c pid_sw.c`
- `sw/build_host/run.txt` `build_host/th.exe ../tb/vectors`
- `sw/build_host/run0.txt` `build_host/th0.exe ../tb/vectors`

## 2. C reference v1.1 (`sw/pid_sw.h/.c`, C99, `stdint.h`, chỉ dùng `q16.h`)
- Thêm vào `pid_sw_t` (giữ nguyên các trường v1.0 và ý nghĩa): `uint8_t spw_en, ff_en, slew_en; q16_t beta, ff, slew_r,
  u_prev;` và cờ của bước gần nhất `uint8_t flags` (bit0 SAT, bit1 AWF, bit2 OVF, bit3 SLW — đúng FLAG_* của Golden).
- `pid_sw_init` / `pid_sw_soft_reset`: như v1.0, thêm u_prev = 0; init đặt beta = 0x0001_0000, các *_en = 0.
- `pid_sw_step` tính ĐÚNG thứ tự và phép toán của Golden v1.1 (a, a', b, c, c', d, d'), cùng luật bão hòa / làm tròn
  của `q16.h`, cùng điều kiện đếm OVF (chỉ phép thật sự dùng). Khi mọi *_en = 0 phải trùng bit v1.0.
- Không float, không malloc; biên dịch được cho RV32I (không phụ thuộc host) — chỉ phép nhân 64 bit như v1.0.

## 3. Host test (`sw/test_host.c`)
- Giữ nguyên kiểm v1.0 (vec_*: 10/2/5 word mỗi bước, kể cả flags 3 bit).
- Thêm kiểm v1.1 trên `vecx_cfg.hex` (14 word), `vecx_in.hex` (2), `vecx_exp.hex` (6): áp cờ w0 theo đúng thứ tự Golden
  (SOFT_RST trước, rồi preset I_STATE / U_PREV), cấu hình BETA / SLEW_R / FF / *_en, chạy bước, so OUT, I, D, P, flags
  (4 bit), U_PREV. In tối đa 20 mismatch đầu; dòng cuối dạng `v1.0: N steps, M mismatch; v1.1: N steps, M mismatch`.
- Thoát 0 khi cả hai bộ 0 mismatch.

## 4. Driver `sw/pid_hw.h` (static inline, chỉ dùng macro của `pid_regs.h`)
Giữ nguyên hàm v1.0. Thêm: `pid_hw_ext_enable(uint32_t spw_mask, uint32_t ff_mask, uint32_t slew_mask)` (đọc-sửa-ghi
EXT_CTRL, giữ BANK = 0 và SHADOW_EN hiện tại); `pid_hw_set_ff(uint32_t k, int32_t ff)`;
`pid_hw_config_x(uint32_t k, int32_t beta, int32_t slew_r)` và `pid_hw_preset_uprev(uint32_t k, int32_t u)` (bật BANK,
ghi, trả BANK = 0); `pid_hw_shadow(int on)`; `pid_hw_commit(void)` (ghi COMMIT; trả ngay — phần cứng tự chờ nếu BUSY);
`pid_hw_commit_pending(void)` (đọc EXT_STATUS.PEND); `pid_hw_slew_flags(void)` (EXT_STATUS.SLW). Không chờ vô hạn.
`pid_hw_present()` so `PID_ID_VALUE` (đã là 0x5049_4411).

## 5. Nghiệm thu (worker tự chạy, đúng nguyên văn, từ thư mục `sw/`)
1. `gcc -O2 -Wall -Wextra -Werror -std=c99 -o build_host/th.exe test_host.c pid_sw.c` — 0 warning.
2. `build_host/th.exe ../tb/vectors` — `v1.0: 12571 steps, 0 mismatch; v1.1: 8467 steps, 0 mismatch` (số bước theo meta).
3. `gcc -O0 -Wall -Wextra -Werror -std=c99 -fsanitize=undefined -fno-sanitize-recover=all -o build_host/th0.exe test_host.c pid_sw.c`
   rồi `build_host/th0.exe ../tb/vectors` — cùng kết quả, không lỗi UBSan. (Nếu gcc host không hỗ trợ
   `-fsanitize=undefined` trên Windows: ghi rõ vào báo cáo, không coi là lỗi.)
4. Thư mục `sw/build_host/` có thể chưa tồn tại: tạo bằng cách để gcc báo lỗi rồi ghi vào báo cáo — Opus sẽ tạo trước.
5. KHÔNG chạy Quartus, Questa, OpenLane.

## Phản hồi lỗi cũ
(trống)
