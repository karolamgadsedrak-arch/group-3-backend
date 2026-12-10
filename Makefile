PYTHON ?= python3
N ?= 5000
SEED ?= 1
SEEDS ?= 1,2,3,4,5
JOBS ?= 2

.PHONY: sim regress directed test lint wave clean
sim:
	$(PYTHON) tools/run.py sim --n $(N) --seed $(SEED) --jobs $(JOBS)
regress:
	$(PYTHON) tools/run.py regress --n $(N) --seeds $(SEEDS) --jobs $(JOBS)
directed:
	$(PYTHON) tools/run.py directed --jobs $(JOBS)
test:
	$(PYTHON) tools/run.py test --n $(N) --seeds $(SEEDS) --jobs $(JOBS)
lint:
	$(PYTHON) tools/run.py lint
wave:
	$(PYTHON) tools/run.py sim --n $(N) --seed $(SEED) --jobs $(JOBS) --trace
clean:
	$(PYTHON) tools/run.py clean
