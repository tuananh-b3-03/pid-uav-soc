---
name: delegate-router
description: Use in pid-uav-soc before reading any large file yourself (Quartus .rpt, Questa/Verilator/fast_regress logs, big .v or .dis files), before asking a worker to write RTL/firmware, or when Gemini/Groq/OpenRouter/Antigravity quota or routing comes up. Decides what to delegate (ask_gemini.ps1 read-only Q&A, agy_worker.ps1 RTL worker, agent_router.ps1 roles) and gives the exact commands.
---

# Delegation router (Opus keeps spec, testbench, review, sign-off)

## 1. Decide
| Situation | Do |
|---|---|
| Need a fact / summary out of a big file (> ~40 KB, or > ~600 lines) and only the answer matters | `ask_gemini.ps1` (section 2) |
| Timing failing, DSP/ALM jump, latch warning | First `bash scripts/quartus_triage.sh` + skill `quartus-timing-triage`; `ask_gemini` only for the follow-up question on a specific report section |
| Long sim log, find the first failure | First `bash scripts/logtail.sh <log>`; `ask_gemini` only if the tail is not enough |
| New module / FSM / new logic per a locked spec | RTL worker `agy_worker.ps1` (section 3); Gemini API / Sonnet agent only as fallback ([[rtl-worker-fallback]]) |
| Wiring, a register slice, a <= 30-line fix following an existing pattern | Opus does it (CLAUDE.md 3b, commit says "Opus tự sửa") |
| Project overview for a new session | `agent_router.ps1 -Role scan` (writes `.ai_workspace/context_summary.md`) |
| Q16.16 widths / saturation / FSM table to cross-check | `agent_router.ps1 -Role math` (input `.ai_workspace/math_request.md`) |

Never delegate a verdict. PASS/FAIL, setup >= 1.0 ns, "no latch", "bit-exact" come from the scripts and pytest
(`signoff.sh`, `fast_regress.sh`, `questa_suite.sh`, `pytest model/`), never from a model's summary.
Never send secrets (`.env`, keys) as attachments.

## 2. `ask_gemini.ps1` - read-only question bridge
```
powershell.exe -NoProfile -ExecutionPolicy Bypass -File ./scripts/ask_gemini.ps1 -Question "<question>" -Attach <f1>,<f2> [-Out .ai_workspace/<name>.md]
powershell.exe -NoProfile -ExecutionPolicy Bypass -File ./scripts/ask_gemini.ps1 -QuestionFile .ai_workspace/q.md -Attach <f>
```
- Use exactly this prefix (it is allow-listed in `.claude/settings.local.json`; other forms ask for permission).
- Order: Antigravity CLI `agy` (gemini-3.8-flash-high, `scripts/agy_readonly.json` denies write_file/command) ->
  on any agy failure (quota, timeout, error, empty answer) the Gemini API key pool (`GEMINI_API_KEYS`,
  `gemini-3.5-flash-lite` first, then 3.8-flash / 3.5-flash, key in the header). `-Backend agy|api` forces one.
- Speed: API ~2-5 s, agy ~40-100 s. For a quick extraction where nothing needs exploring, `-Backend api` is fine.
- API path inlines attachments with line numbers, each capped at `-MaxKB` (300, head + tail kept; the header notes
  what was dropped). Pre-filter huge logs first (`logtail.sh`, `grep -n`).
- Output: `-Out` file (default `.ai_workspace/gemini_out.md`; use a distinct `-Out` when calls run in parallel).
  Header comment says which backend answered and why a fallback happened. stdout is one line: `OK backend=... -> file`
  or `FAIL`; exit 1 = no backend answered.
- **Verify before use**: the answer cites `path:line`; spot-check the numbers you will act on (`sed -n 'Np' file`).
  If it says NOT FOUND IN FILES, read the file section yourself.
- The user watches runs live in the "agy live" window (`scripts/agy_watch.ps1`, auto-opened; `-NoWatch` to skip).
  Per-run logs: `.ai_workspace/agy_runs/<stamp>_<tag>.jsonl` (+ `.agy` events, `.stderr.txt`).

## 3. RTL worker: `agy_worker.ps1`
```
powershell.exe -NoProfile -ExecutionPolicy Bypass -File ./scripts/agy_worker.ps1 -Spec .ai_workspace/spec_<X>.md -Worktree ../pid-worker [-Model claude-sonnet-4-6] [-TimeoutMin 60]
```
- Preconditions (Opus): spec has `Files được phép sửa` / `Files CẤM sửa`; locked testbench committed on the branch
  BEFORE the run; worktree on its own branch (never master).
- The script builds the agy permission file from the spec (write only the allowed files; deny tb/, model/, scripts/,
  .claude/, CLAUDE.md, spec, report/, results/, fpga/*.qsf; commands only fast_regress / lint / Questa (LIB w_ag) via
  WSL; no Quartus, no git commit/push/reset), runs headless, then checks mechanically: changed files vs allowed list,
  `lint_off`/waivers added, tb touched, denied actions. Report: `.ai_workspace/worker_report.md` in the worktree +
  metrics line in `.ai_workspace/agy_runs/`.
- After it returns: skill `rtl-review` on the worktree diff, then `fast_regress`, Questa, sign-off as usual. Failures go
  to `Phản hồi lỗi cũ` in the spec and the worker is re-run (max 3 attempts, CLAUDE.md step 4).
- `--dangerously-skip-permissions` is not used (blocked by Claude Code auto mode, and against the trial rules).

## 4. Quota notes
- agy quota is per Google account and not documented; a quota failure shows up as `agy failed -> ...` in the output
  header and the API takes over automatically. Record the first real quota message in memory
  [[antigravity-worker-trial]].
- Groq 8 000 TPM: only single-module prompts via `agent_router.ps1 -Role code` (CLAUDE.md section 4).
