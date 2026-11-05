AXIS ?= roll
PY ?= python3

.PHONY: test w1 tune sweep w2 w3 w4 regmap vectors hosttest unitvec unit qmul_synth \
        fw fw_install sim sim_fw bench bench32k baseline fw_restore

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

# --- Week 5: arithmetic units (ModelSim) and stand-alone q_mul synthesis (Quartus)
unitvec:
	$(PY) model/gen_unit_vectors.py

unit: unitvec             # tb_q_mul, tb_sat_add, tb_clamp_cmp -> results/w5_unit_tests.csv
	cd tb && vsim -c -do run_unit.do
	$(PY) model/parse_unit_log.py tb/transcript

qmul_synth:               # DSP count (REQ-03) and fmax of q_mul -> results/synth_q_mul_synth.csv
	cd fpga/qmul && quartus_sh --flow compile q_mul_synth
	$(PY) model/parse_quartus.py q_mul_synth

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
	cp tb/firmware_bringup.hex tb/firmware.hex
