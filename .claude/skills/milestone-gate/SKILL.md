---
name: milestone-gate
description: Use in pid-uav-soc before declaring a sub-step or milestone ✅ APPROVED, before tagging, or before moving to the next step. Runs the sign-off (scripts/signoff.sh), checks the gates (fast_regress, Questa suite, Quartus setup ≥ 1.0 ns, pytest, Golden Model bit-exact), and records the result in progress.txt / docs/decisions.md and git.
---

# Milestone gate

## 1. Preconditions (seconds)
```bash
git status --short                                   # only intended files; tb/ not mixed with rtl/ (hook enforces)
git log --oneline $(cat .ai_workspace/last_questa.sha 2>/dev/null)..HEAD -- rtl/ | wc -l   # RTL commits since Questa
```
- Sub-step (one module / one firmware piece) → 2a. Milestone end → 2b.
- commit-msg hook (`git config core.hooksPath scripts/git-hooks`) refuses: an existing tb/golden model modified together
  with RTL (`[tb+rtl]` override, say why) and a 6th RTL commit without a Questa PASS (`[no-questa]`).

## 2a. Sub-step gate
```bash
bash scripts/fast_regress.sh [--strict new.v]        # background: lint + run_unit + run_pid + pytest
bash scripts/questa_suite.sh <tag>                   # background: run_unit, run_pid, run_tb, run_tb PID=1
```

## 2b. Milestone gate — one command, background
```bash
bash scripts/signoff.sh <tag>            # --skip-fast if fast_regress just passed on this HEAD
```
Order: fast_regress → Quartus ‖ Questa suite → pytest (fresh reports). Never start another Quartus job meanwhile.
Read only the summary at the end of `.ai_workspace/signoff_<tag>.log`; on FAIL `bash scripts/logtail.sh <log>`;
timing → skill `quartus-timing-triage`. HIL (`make hil_sim`) and board runs (`docs/board_runbook.md`) are extra
gates when the milestone touches firmware/HIL.

## 3. Gates (all required for ✅ APPROVED)
- fast_regress PASS; Questa suite PASS (EXP counts in `scripts/questa_suite.sh` updated for new tb);
  Quartus setup ≥ 1.0 ns, hold ≥ 0, 0 latch, 0 Critical Warning; pytest `model/` all pass;
  RTL / C vs Golden Model 0 mismatch (README "Quy ước bất biến": 1 bit off is a bug).

## 4. Record
- `progress.txt`: `  - <step> XONG: <what> (<who wrote it>, Opus duyệt). <tb> PASS; Questa a/b; Quartus setup +x.xxx ns
  (f MHz), ALM, reg, DSP, 0 latch; pytest n/n. Tiếp: <next>.`
- Decision `Dxx` in `docs/decisions.md` (continue after the last D number), README table row updated.
- Numbers in `report/` only via CSV + `python report/scripts/make_tables.py` (never typed into .tex).
- Commit results/docs separately from RTL; tag only when the user asks.
