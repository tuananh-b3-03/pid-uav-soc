---
name: rtl-review
description: Use in pid-uav-soc right after a worker (agy / Gemini / Sonnet agent) returns new or changed Verilog/C, before starting Questa or Quartus. Static review checklist of the git diff (scope, latches, FSM/datapath split, reset, X sources, MMIO/regmap rules, Q16.16 bit-exactness vs the Golden Model) plus the automatic checks to run.
---

# RTL / firmware review before simulation

Review the **diff**: `git -C ../pid-worker diff --stat`, then per file.

## 0. Scope (reject without reading further if violated)
- Only files in the spec's `Files được phép sửa` changed; nothing in `tb/`, `model/*.py`, `.ai_workspace/spec.md`.
- Generated files never edited by hand: `sw/pid_regs.h`, `rtl/pid/pid_regs.vh`, `docs/regmap.md`
  (`python model/regmap.py`), `tb/vectors/*` (`python model/gen_vectors.py`), `report/tables/*`.

## 1. Automatic first
```bash
MSYS_NO_PATHCONV=1 wsl.exe -d Ubuntu -- bash /mnt/d/Pre-thesis/Week1/pid-uav-soc/scripts/lint_verilator.sh --strict new1.v
python -m pytest model/test_pid_rtl_static.py -q      # RTL schedule / STATUS / CTRL = model + regmap
bash scripts/fast_regress.sh --strict new1.v          # background
```

## 2. What lint does not prove
**Structure** — every `always @(*)` assigns defaults first, `case` has `default`; sequential only in
`always @(posedge clk or negedge rst_n)` with `<=`; FSM state register separate from next-state logic, illegal state →
IDLE; every register that leaves the module has a reset value; no `initial`/`#delay` in `rtl/`; Verilog-2001 only.

**X sources** (Verilator is 2-state) — unmapped MMIO reads return 0, never `'bx`; counters/pointers reset.

**MMIO (CLAUDE.md §2.3, D14/D15)** — new registers on 4-byte offsets, added through `model/regmap.py` (one source);
write while BUSY ignored + `WERR`; CFG_ERR refuses START; `ready` stays 1.

**Q16.16** — `$signed` operands, 64-bit product, `prod[47:16]`; rounding `floor(x·2^k + 0.5)`; overflow bits
`[63:47]`/`[63:62]` as in the Golden Model; saturation + clamping anti-windup; operation order a–d of
`model/pid_float.py`. C: `int32_t`/`int64_t`, same order. Bit-exact vectors decide, not reading.

## 3. Verdict
Findings → `Phản hồi lỗi cũ` in the spec (file:line, rule, expected), rerun the worker (max 3). Opus may fix ≤ 30 lines
of wiring/syntax ("Opus tự sửa"), never new logic. Clean → simulations in the background with own library
(`vsim -c -do "set LIB w_<task>; do run_<x>.do"`).
