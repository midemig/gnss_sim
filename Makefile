# gnss_sim: one-command entry points. PYTHON: an interpreter with requirements.txt installed.
PYTHON ?= $(if $(wildcard $(CURDIR)/../../.venv/bin/python),$(abspath $(CURDIR)/../../.venv/bin/python),python3)
export PYTHONPATH := $(CURDIR)/gnss_sim_core:$(CURDIR)/gnss_sim_tools:$(PYTHONPATH)
URJC_WORLD ?= $(HOME)/inout_ws/src/urjc_campus_world
BAGS ?= $(HOME)/bagfiles

.PHONY: all test synthetic validate phase1 sensitivity scene extract ros clean

all: test validate

test:
	cd gnss_sim_core && $(PYTHON) -m pytest -q tests
	cd gnss_sim_tools && $(PYTHON) -m pytest -q tests

synthetic:
	$(PYTHON) -m gnss_sim_tools.synthetic --out out/synthetic

phase1:
	$(PYTHON) -m gnss_sim_tools.phase1 --out out/phase1

# reproduces every figure and metric of docs/report_phase1.md from the data committed in data/
validate: test synthetic phase1
	mkdir -p docs/figures
	cp out/phase1/figures/*.png out/phase1/figures/*.gif docs/figures/
	cp out/synthetic/skyplots.png docs/figures/synthetic_skyplots.png
	cp out/synthetic/grid.png docs/figures/synthetic_grid.png
	cp out/phase1/metrics.md docs/phase1_metrics.md

sensitivity:
	URJC_WORLD=$(URJC_WORLD) $(PYTHON) -m gnss_sim_tools.sensitivity --out out/sensitivity
	cp out/sensitivity/sensitivity.md docs/phase1_sensitivity.md

# regenerate the committed inputs (needs the urjc_campus_world checkout and the original bags)
scene:
	$(PYTHON) -m gnss_sim_tools.gazebo_scene $(URJC_WORLD)/worlds/urjc_campus_scan.world \
	  $(URJC_WORLD)/models:$(URJC_WORLD)/ThirdParty/urjc-building-3-world/models:$(URJC_WORLD)/ThirdParty/urjc-trains-world/models \
	  data/urjc/urjc_scene.npz

extract:
	$(PYTHON) -m gnss_sim_tools.extract $(BAGS)/gps_inout_1 data/urjc/gi1_gnss.npz
	$(PYTHON) -m gnss_sim_tools.extract $(BAGS)/gps_inout_2 data/urjc/gi2_gnss.npz
	$(PYTHON) -m gnss_sim_tools.extract $(BAGS)/gps_inout_bridge_1 data/urjc/gb1_gnss.npz

ros:
	cd ../.. && colcon build --packages-select gnss_sim_ros --symlink-install

clean:
	rm -rf out
