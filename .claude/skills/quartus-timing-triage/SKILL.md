---
name: quartus-timing-triage
description: Use after a Quartus compile of pid-uav-soc when setup slack < 1.0 ns, hold < 0, a pytest timing/resource test fails, the DSP or ALM count jumps, or latch warnings appear. Finds the cause from short report extracts and fixes it in cost order (qsf -> register slice -> architecture -> RTL rewrite).
---

# Quartus timing / resource triage

Find the cause in minutes without reading full `.rpt` files, then apply the cheapest fix. One Quartus job at a time.

## 1. Short form only
```bash
bash scripts/quartus_triage.sh            # summary, slack per clock/corner, DSP owners
bash scripts/quartus_triage.sh --paths    # + top 6 setup paths -> fpga/wp.txt, fpga/wp_detail.txt
python model/parse_quartus.py pid_uav_soc --compare     # F8 table (results/w7_synth_compare.csv)
```
Never `cat` the full fit/sta report; grep a named section, or `ask_gemini.ps1` with the section attached.

## 2. Classify the worst path, fix in this order
| # | Symptom | Fix | Cost |
|---|---|---|---|
| a | DSP count above REQ (PID engine budget 3 DSP, D16) | check `q_mul` is the only multiplier; constant multiplies → shift-add | small RTL |
| b | Path = CPU bus decode → MMIO register file → read mux | register the read data / decode strobe in `pid_mmio` | Opus ≤ 30 lines |
| c | Path inside the PID datapath (adder → saturate → compare chain, D17) | extra pipeline stage → changes the 12-cycle schedule → spec + model `pid_arch.py` first | spec cycle |
| d | Path inside the RV32I core (forwarding / ALU) | not PID work; record, keep as baseline | — |
| e | I/O / UART pins | check SDC (`fpga/pid_uav_soc.sdc`) before RTL | SDC |

Hold < 0 is almost always clock/SDC. Any schedule change must keep `model/test_pid_rtl_static.py` (RTL schedule =
model) passing.

## 3. Close
Full compile → `python -m pytest model -q` → decision `Dxx` (cause, fix, before/after) + a `progress.txt` line.
