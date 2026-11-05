AXIS ?= roll
PY ?= python3

.PHONY: test w1 tune sweep w2 w3 vectors hosttest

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

hosttest: vectors
	$(MAKE) -C sw -f host.mk test test_sa bench
