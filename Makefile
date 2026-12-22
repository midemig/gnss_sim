# gnss_sim: one-command entry points. PYTHON: an interpreter with requirements.txt installed.
PYTHON ?= $(if $(wildcard $(CURDIR)/../../.venv/bin/python),$(abspath $(CURDIR)/../../.venv/bin/python),python3)
export PYTHONPATH := $(CURDIR)/gnss_sim_core:$(CURDIR)/gnss_sim_tools:$(PYTHONPATH)
URJC_WORLD ?= $(HOME)/inout_ws/src/urjc_campus_world
BAGS ?= $(HOME)/bagfiles

.PHONY: all test synthetic validate phase1 phase2 phase3 rtk rtk_validation extract_rtk driver_ws sensitivity sensitivity2 sensitivity3 render scene scene_v2 extract ros clean

all: test validate

test:
	cd gnss_sim_core && $(PYTHON) -m pytest -q tests
	cd gnss_sim_tools && $(PYTHON) -m pytest -q tests

synthetic:
	$(PYTHON) -m gnss_sim_tools.synthetic --out out/synthetic

phase1:
	$(PYTHON) -m gnss_sim_tools.phase1 --out out/phase1

phase2:
	$(PYTHON) -m gnss_sim_tools.phase2 --out out/phase2

phase3:
	$(PYTHON) -m gnss_sim_tools.phase3 --out out/phase3

# RTK / correction-link scenarios (emulator + base + link without ROS)
rtk:
	$(PYTHON) -m gnss_sim_tools.rtk_scenarios --out out/rtk
	cp out/rtk/figures/*.png docs/figures/
	cp out/rtk/metrics.md docs/phase4_rtk_metrics.md

# RTK behaviour model vs the ZED-F9P recordings of 2026-12-22 (NTRIP from MAD1 on/off; data/urjc/rtk)
rtk_validation:
	$(PYTHON) -m gnss_sim_tools.rtk_validation --out out/rtk_validation
	cp out/rtk_validation/figures/*.png docs/figures/
	cp out/rtk_validation/metrics.md docs/phase6_rtk_validation_metrics.md

# the robot's GNSS stack (summitXL: ublox driver, ntrip_client, robot_bringup) built next to gnss_sim_ros
SUMMITXL ?= $(HOME)/Easynav/src/summitXL
driver_ws:
	third_party/setup_driver_ws.sh $(SUMMITXL)

render:
	$(PYTHON) -m gnss_sim_tools.render "data/urjc/urjc_scene.npz:v1 - mundo Gazebo" \
	  "data/urjc/urjc_scene_v2.npz:v2 - Catastro + IGN MDSn" docs/figures/render_v1_v2.png --paths

# reproduces every figure and metric of docs/report_phase{1,2}.md from the data committed in data/
validate: test synthetic phase1 phase2 phase3
	mkdir -p docs/figures
	cp out/phase1/figures/*.png out/phase1/figures/*.gif docs/figures/
	cp out/phase2/figures/*.png docs/figures/
	cp out/phase2/metrics.md docs/phase2_metrics.md
	cp out/phase3/figures/*.png docs/figures/
	cp out/phase3/metrics.md docs/phase3_metrics.md
	cp out/synthetic/skyplots.png docs/figures/synthetic_skyplots.png
	cp out/synthetic/grid.png docs/figures/synthetic_grid.png
	cp out/phase1/metrics.md docs/phase1_metrics.md

sensitivity:
	URJC_WORLD=$(URJC_WORLD) $(PYTHON) -m gnss_sim_tools.sensitivity --out out/sensitivity
	cp out/sensitivity/sensitivity.md docs/phase1_sensitivity.md

sensitivity2:
	$(PYTHON) -m gnss_sim_tools.sensitivity2 --out out/sensitivity2
	cp out/sensitivity2/sensitivity.md docs/phase2_sensitivity.md

sensitivity3:
	$(PYTHON) -m gnss_sim_tools.sensitivity3 --out out/sensitivity3
	cp out/sensitivity3/sensitivity.md docs/phase3_sensitivity.md

# regenerate the committed inputs (needs the urjc_campus_world checkout and the original bags)
scene:
	$(PYTHON) -m gnss_sim_tools.gazebo_scene $(URJC_WORLD)/worlds/urjc_campus_scan.world \
	  $(URJC_WORLD)/models:$(URJC_WORLD)/ThirdParty/urjc-building-3-world/models:$(URJC_WORLD)/ThirdParty/urjc-trains-world/models \
	  data/urjc/urjc_scene.npz

# scene v2: Catastro footprints + IGN MDSn heights (FETCH=--fetch downloads the sources again)
scene_v2:
	$(PYTHON) -m gnss_sim_tools.catastro_scene $(FETCH)
	$(PYTHON) -m gnss_sim_tools.catastro_scene --vegetation ndsm --out data/urjc/urjc_scene_v2_ndsmveg.npz

extract:
	$(PYTHON) -m gnss_sim_tools.extract $(BAGS)/gps_inout_1 data/urjc/gi1_gnss.npz
	$(PYTHON) -m gnss_sim_tools.extract $(BAGS)/gps_inout_2 data/urjc/gi2_gnss.npz
	$(PYTHON) -m gnss_sim_tools.extract $(BAGS)/gps_inout_bridge_1 data/urjc/gb1_gnss.npz

RTK_BAGS ?= /mnt/disco/ClaudeData
extract_rtk:
	for b in 121547 122155 123022 123248; do \
	  $(PYTHON) -m gnss_sim_tools.extract_rtk $(RTK_BAGS)/summit_20261222_$$b data/urjc/rtk/rtk_$$b.npz; done

ros:
	cd ../.. && colcon build --packages-select gnss_sim_ros --symlink-install

clean:
	rm -rf out
