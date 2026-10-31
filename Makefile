AXIS ?= roll
PY ?= python3

.PHONY: test w1 tune

test:
	$(PY) -m pytest model -q

w1:
	$(PY) model/run_w1_step.py

tune:
	$(PY) model/tune_w1.py $(AXIS)
