AXIS ?= roll
PY ?= python3

.PHONY: w6 pidsim mutate w7sim w7fw w7synth w8 test w1 tune sweep w2 w3 w4 regmap vectors hosttest \
        fw fw_install sim sim_fw bench bench32k baseline fw_restore \
        hil_golden hil_fw_sim hil_sim hil_fw_board board_build board_compare ledtest_sim w11 w11_sim report_tables

# Firmware/simulation targets. On Windows they need riscv-none-elf-gcc, vsim and
# the Unix tools of Git for Windows (cp, rm, sh) on PATH, e.g.
#   $$env:Path += ";D:\Git\usr\bin"
BENCH_SRCS := bench_main.c pid_sw.c pid_sw_sa.c pid_float.c

test:
	$(PY) -m pytest model -q

w1:
	$(PY) model/run_w1_step.py

tune:
	$(PY) model/tune_w1.py $(AXIS)

sweep:
	$(PY) model/sweep_plant.py --retune

w2:
	$(PY) model/analyze.py

w3:
	$(PY) model/w3_antiwindup.py

vectors:
	$(PY) model/gen_vectors.py

regmap:
	$(PY) model/regmap.py

w4: regmap
	$(PY) model/pid_arch.py

hosttest: vectors
	$(MAKE) -C sw -f host.mk test test_sa bench

# --- RV32I firmware and ModelSim ---------------------------------------------
fw:                       # build the bring-up firmware (sw/main.c)
	$(MAKE) -C sw clean
	$(MAKE) -C sw

fw_install: fw            # ... and copy it to tb/ and fpga/
	$(MAKE) -C sw install

sim:                      # embedded RV32I self-test, prints [PASS]/[FAIL]
	cd tb && vsim -c -do run_tb.do

sim_fw:                   # run tb/firmware.hex
	cd tb && vsim -c -do "set FW 1; do run_tb.do"

# SW baseline (Week 3). Only tb/firmware.hex is replaced; fpga/ is never touched.
# Run `make fw_restore` afterwards to put the bring-up firmware back.
bench:                    # 16 KB IMEM, no soft-float: int64 + shift-add variants
	$(MAKE) -C sw clean
	$(MAKE) -C sw SRCS_C="$(BENCH_SRCS)" EXTRA=-DNO_F32
	cp sw/build/firmware.hex tb/firmware.hex
	cd tb && vsim -c -do "set FW 1; set CYC 3000000; do run_tb.do"
	$(PY) model/parse_bench_log.py tb/transcript --source modelsim

bench32k:                 # SIMULATION ONLY: 32 KB IMEM, all three variants incl. soft-float
	$(MAKE) -C sw clean
	$(MAKE) -C sw SRCS_C="$(BENCH_SRCS)" LDS=link_sim32k.ld HEX_WORDS=8192
	cp sw/build/firmware.hex tb/firmware.hex
	cd tb && vsim -c -do "set FW 1; set IMEM_AW 13; set CYC 6000000; do run_tb.do"
	$(PY) model/parse_bench_log.py tb/transcript --source modelsim_imem32k

baseline:                 # re-parse the last transcript
	$(PY) model/parse_bench_log.py tb/transcript --source modelsim

fw_restore:               # bring-up firmware back into tb/ (fpga/ untouched by bench)
	$(PY) -c "import shutil; shutil.copy('tb/firmware_bringup.hex', 'tb/firmware.hex')"

w6: regmap
	python model/gen_core_vectors.py
	python -m pytest model/test_pid_rtl_static.py -q

pidsim: w6
	cd tb && vsim -c -do run_pid.do
	python model/parse_pid_log.py tb/transcript

mutate:
	python model/run_mutations.py

# Week 7: SoC with the PID engine (PID_MMIO_PRESENT)
w7sim:                    # self-test, scratch bank then real engine
	cd tb && vsim -c -do run_tb.do
	cd tb && vsim -c -do "set PID 1; do run_tb.do"

w7fw: fw_install          # bring-up firmware on the SoC with the engine
	cd tb && vsim -c -do "set PID 1; set FW 1; set CYC 800000; do run_tb.do"

w7synth:                  # full SoC build + F8 summary
	cd fpga && quartus_sh --flow compile pid_uav_soc
	python model/parse_quartus.py pid_uav_soc --compare results/w7_synth_baseline_nopid.csv

# Week 8: F7 firmware (sw/pid_test.c) on the SoC with the engine; only tb/firmware.hex is replaced
# (fpga/ keeps the bring-up firmware). No rm/cp: works with make on plain Windows.
w8:
	$(MAKE) -C sw -B SRCS_C=pid_test.c
	$(PY) -c "import shutil; shutil.copy('sw/build/firmware.hex', 'tb/firmware.hex')"
	cd tb && vsim -c -do "set PID 1; set FW 1; set CYC 2000000; do run_tb.do"
	$(PY) model/parse_hw_log.py tb/transcript

# Week 9: HIL. Plant on the PC (hil/hil_host.py), PID on the SoC; protocol in sw/hil_fw.c (D22).
#   hil_golden    closed loop with the Golden Model only (reference logs, metrics, figure)
#   hil_sim       hil_fw.c at 8 clocks/bit in tb/firmware.hex, then every scenario replayed on the RTL SoC
#   hil_fw_board  hil_fw.c at 115200 baud -> sw/build/firmware.hex (for fpga/ in Week 10; not copied)
# After hil_sim, `make fw_restore` puts the bring-up firmware back into tb/.
hil_golden:
	$(PY) hil/hil_host.py --backend golden --scenario all

hil_fw_sim:
	$(MAKE) -C sw -B SRCS_C=hil_fw.c EXTRA=-DHIL_BAUDDIV=8
	$(PY) -c "import shutil; shutil.copy('sw/build/firmware.hex', 'tb/firmware.hex')"

hil_sim: hil_fw_sim
	$(PY) hil/hil_host.py --backend sim --scenario all

hil_fw_board:
	$(MAKE) -C sw -B SRCS_C=hil_fw.c

# Week 10: board (docs/board_runbook.md). board_build compiles the three FPGA images ahead of time
# (fpga/output_files/pid_uav_soc_{hil,f7,bench}.sof); programming and runs are in the runbook.
board_build:
	$(PY) fpga/board.py build all

board_compare:
	$(PY) model/w10_board_compare.py

# Week 10 without UART: sw/ledtest.c (LEDR shows the results, D25). ledtest_sim runs it on the RTL SoC and checks the
# "LEDTEST,..." UART line against the expected values; `make fw_restore` afterwards. Board image: fpga/board.py build ledtest.
ledtest_sim:
	$(MAKE) -C sw -B SRCS_C=ledtest.c
	$(PY) -c "import shutil; shutil.copy('sw/build/firmware.hex', 'tb/firmware.hex')"
	cd tb && vsim -c -do "set PID 1; set FW 1; set CYC 2000000; do run_tb.do"
	$(PY) model/w10_ledtest.py --log tb/transcript

# Week 11: extended verification (D24) and report tables.
#   w11      Golden: E4 (CFG_LIVE gain scheduling), E5 (30 s soak), HIL on the 81 sweep plants, figures, report tables
#   w11_sim  RTL (needs hil_fw_sim firmware in tb/): E4 and three corner plants of the sweep
w11:
	$(PY) hil/hil_host.py --backend golden --scenario E4 E5 --summary w11_hil_golden
	$(PY) hil/sweep_hil.py --backend golden
	$(PY) model/w11_figures.py
	$(PY) report/scripts/make_tables.py

w11_sim: hil_fw_sim
	$(PY) hil/hil_host.py --backend sim --scenario E4 --summary w11_hil_sim
	$(PY) hil/sweep_hil.py --backend sim --plants 1 14 27

report_tables:
	$(PY) report/scripts/make_tables.py
