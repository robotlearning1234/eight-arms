PY := .venv/bin/python
export OMP_NUM_THREADS := 1
# The simulator's random cells depend on Python's hash seed.
export PYTHONHASHSEED := 0

.PHONY: setup check verify baseline plan plan-short view video
setup:           ## Python 3.10 environment in .venv (needs uv, and g++ for the planner)
	uv venv -q --allow-existing --python 3.10 .venv
	uv pip install --require-hashes --python $(PY) -r requirements.txt
check:           ## fast tests: checks catch planted contacts, saved plans replay (three to eight minutes)
	$(PY) -m pytest -q tests
verify:          ## replay every saved plan and compare with the saved numbers
	$(PY) bench/run.py verify results/planner --jobs 4
	$(PY) bench/run.py verify results/planner_short --jobs 4
baseline:        ## replay the ten cuArms plans and compare with the saved numbers
	$(PY) bench/run.py baseline --jobs 4
plan:            ## plan the ten benchmark episodes from scratch into results/mine
	$(PY) bench/run.py plan cuarms --planner planner --name mine --jobs 1
plan-short:      ## the same with the short planner
	$(PY) bench/run.py plan cuarms --planner planner_short --name mine_short --jobs 1
view:            ## open a saved plan in the MuJoCo viewer
	$(PY) bench/view.py cuarms 0
video:           ## render it to eight_arms.mp4 instead (needs ffmpeg)
	$(PY) bench/view.py cuarms 0 --video eight_arms.mp4
