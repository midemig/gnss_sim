# gnss_sim: a geometric GNSS measurement simulator for indoor/outdoor robots

Given the receiver position, the time and a 3D model of the surroundings, `gnss_sim` computes what a GNSS receiver
would measure: satellites in line of sight, blocked, behind foliage or received through walls and roofs; single-bounce
specular reflections (NLOS bias and code multipath through a numerical early-minus-late DLL); C/N0 from the antenna
pattern, Fresnel coefficients (ITU-R P.2040) and penetration/foliage losses; atmospheric residuals; and the receiver's
weighted least squares fix with the covariance it would report, next to the true error.

Status: **phases 1-6 done**: geometry and visibility, signal and receiver physics, receiver navigation filter,
ZED-F9P emulation with the real driver + NTRIP + correction links + RTK (behaviour model), session atmosphere and
real orbit/clock errors; validated against real u-blox ZED-F9P recordings of an indoor/outdoor robot, the RTK
behaviour calibrated on recordings with NTRIP corrections switched on and off ([`docs/report_phase6.md`](docs/report_phase6.md),
`make rtk_validation`).
Reports (Spanish): [`docs/report_phase1.md`](docs/report_phase1.md), [`docs/report_phase2.md`](docs/report_phase2.md),
[`docs/report_phase3.md`](docs/report_phase3.md), [`docs/report_phase4.md`](docs/report_phase4.md);
calibratable parameters: [`docs/parameters.md`](docs/parameters.md); status: [`docs/PROGRESS.md`](docs/PROGRESS.md).

## Layout

| package | what | depends on |
|---|---|---|
| `gnss_sim_core/` | the physics, pure Python: time scales, RINEX 3/4 navigation reader, broadcast orbits (GPS, Galileo, BeiDou, QZSS, GLONASS), Klobuchar, Saastamoinen + Niell, scene + materials, mesh/point cloud readers, ray casting backends, visibility, DOP, simulator | numpy, pyyaml, pymap3d; optional open3d (fast ray casting), scipy (vegetation heuristic) |
| `gnss_sim_tools/` | offline: bag extraction without ROS (`rosbags` + `mcap`, also whole-file `.mcap.zstd`), NMEA parsing, Gazebo world -> scene, georeferencing, phase-1 validation, figures, synthetic example, sensitivity | gnss_sim_core, matplotlib, rosbags, mcap, zstandard |
| `gnss_sim_ros/` | ROS 2 (Rolling) `ament_python` node: pose (TF or PoseStamped) in, simulated GNSS out | rclpy, gnss_sim_core |

Ray casting backend: `open3d.t.geometry.RaycastingScene` (Embree on the CPU; returns the hit triangle, i.e. its
material, and every intersection along a ray, i.e. the foliage length). A dependency-free brute force
`NumpyBackend` implements the same interface for tests, small scenes and hosts without open3d.

## Install

```bash
python3 -m venv --system-site-packages .venv          # system site: rclpy for the ROS node
.venv/bin/pip install -r requirements.txt
.venv/bin/pip install -e gnss_sim_core -e gnss_sim_tools   # or use PYTHONPATH as the Makefile does
make test                                              # 103 tests
```

ROS 2 node (Rolling):

```bash
cd <colcon ws> && colcon build --packages-select gnss_sim_ros
source install/setup.bash
export PYTHONPATH=<repo>/gnss_sim_core:<venv>/lib/python3.X/site-packages:$PYTHONPATH   # core + pip deps
ros2 launch gnss_sim_ros gnss_sim.launch.py config:=<repo>/config/urjc.yaml \
  scene:=<repo>/data/urjc/urjc_scene.npz pose_source:=tf scene_frame:=world antenna_frame:=gps_link
```

It publishes `~/fix` (`sensor_msgs/NavSatFix`: the simulated WLS solution with the covariance the receiver would
report, `receiver.covariance: residuals | uere | honest`), `~/satellites` (`diagnostic_msgs/DiagnosticArray`: per
satellite azimuth, elevation, visibility, path type LOS / LOS+multipath / NLOS / penetrated / lost, C/N0, code error,
used; plus a summary with DOPs and the true error) and `~/truth` (antenna position, scene frame).

### The simulated receiver behind the robot's real driver (ZED-F9P emulation, NTRIP, correction links, RTK)

`ublox_emulator` presents the simulator as a u-blox ZED-F9P on a pseudo serial port, so the robot's own driver and
launch (KumarRobotics `ublox_gps`, `robot_bringup ardusimple.launch.py`) run unchanged and configure it; a simulated
base station + NTRIP caster (`ntrip_caster`), the robot's `ntrip_client` and a link model (`correction_link`:
internet or radio, coverage from the scene) feed RTCM3 corrections to an RTK behaviour model:

```bash
make driver_ws SUMMITXL=~/Easynav/src/summitXL          # builds the robot's GNSS stack on Rolling (once)
ros2 launch gnss_sim_ros rtk_sim.launch.py config:=$PWD/config/urjc.yaml scene:=$PWD/data/urjc/urjc_scene_v2.npz \
    corrections:=ntrip link:=internet use_sim_time:=true   # emulator + caster + ntrip_client + link + robot driver
python -m gnss_sim_tools.rtk_scenarios                   # the same chain without ROS: tunnels, radio, base distance
```

Offline, a bag can be re-written with the simulated GNSS added or replacing the recorded fix:

```bash
python -m gnss_sim_tools.bag_sim <in bag> <out bag> --gt urjc:gi1 --exclude '/zed2/.*'      # adds /gnss_sim/*
python -m gnss_sim_tools.bag_sim <in bag> <out bag> --gt traj.tum --t0 <POSIX> --lever x y z --replace /gps/fix
```

## Web configurator (prepare a session before running it)

```bash
pip install flask                                   # the only extra dependency (pillow is already required)
python -m gnss_sim_tools.webconfig --port 8765      # then open http://127.0.0.1:8765  (page in Spanish)
python -m gnss_sim_tools.webconfig --check config/sessions/sesion.yaml   # the same previews on the terminal
```

A small local Flask application (`gnss_sim_tools/webconfig`, no ROS, no Gazebo) to choose the scenario, look at
what the simulator itself computes for it and save a YAML that `load_config`, the tools and the ROS nodes read:

- date and time (UTC, with the local time of Madrid), duration; weather / troposphere source (Open-Meteo of the
  date, manual values, random per session, standard), ionosphere, receiver type, constellations, mask, seeds; every
  value that is an ASSUMPTION (not calibrated) is marked, with the help texts of `docs/parameters.md`;
- RTK base station: off, NTRIP over internet (the base is an IGN station chosen from the list in `data/ign`,
  "CERCANA3" = the ERGNSS station nearest to the scene origin, or coordinates typed / clicked on the map) or a
  radio link with the base placed by a click on the top view of the scene;
- previews, recomputed when the form changes: sky plot at a rover point clicked on the scene (visible, blocked by
  the scene, tracked, used; DOP and expected error of the snapshot fix), a time series over the session, the
  baseline and what the RTK behaviour model does with it, the radio coverage map of the scene and the link budget
  at the rover; on demand, the whole chain (ZED-F9P emulator + base + link) with the rover standing at that point;
- save / download the YAML (`config/sessions/` by default), the command lines to use it, load a YAML back.

The YAML carries two new sections, `session` (start, duration, scene, preview point) and `corrections` (base
position and quality, internet and radio link parameters). `ntrip_caster` and `correction_link` take them as the
defaults of their parameters and the three nodes start the simulated clock at `session.start_utc`, so
`ros2 launch gnss_sim_ros rtk_sim.launch.py config:=<yaml> scene:=<npz> corrections:=radio link:=radio` runs the
configured session (`base_lat:=` etc. still override). No extra file is needed for a base inside the world.

Radio link through the scene (`gnss_sim_core/radio.py`, `corrections.radio.model: rays`): direct path with the
penetration loss of every wall crossed, ground reflection (two-ray, coherent) and single-bounce reflections on
facades (image method, added in power), on the same scene and ray caster as the satellites. It is geometric and
NOT calibrated: no diffraction, smooth surfaces, isotropic antennas (all assumptions in the module docstring and
`docs/parameters.md`). `model: log_distance` is the link of phase 4, and what `RadioLink` does without a scene.

Dates later than now have no ephemerides: the latest broadcast orbits are repeated a whole number of ground track
repeat periods earlier (`ephemeris.extrapolate_future`, sky geometry to about 1 degree, checked against real
ephemerides 2 and 20 days ahead: median 0.1-0.5 deg, one GLONASS satellite 4 deg, the two eccentric Galileo
satellites E14/E18 wrong); the weather is the Open-Meteo forecast up to ~16 days and a random draw beyond.

Limits: a pre-run configurator, not live control; one rover point (static) in the previews; the map tiles and
Leaflet come from a CDN (without internet the page shows a schematic plot of the stations instead, everything else
works); the IGN list has coordinates rounded to 0.01 deg and no heights (`python -m
gnss_sim_tools.webconfig.stations` downloads it again). The page's JavaScript is exercised in the tests with Qt's
JavaScript engine and a stub DOM (`gnss_sim_tools/tests/js`), not in a real browser: figures of what it draws are in
`docs/figures/webconfig` (rendered from that harness, they are not browser screenshots).

## Minimal example

```python
from gnss_sim_core import GnssSimulator, load_config
from gnss_sim_core.scene import Scene, box, CONCRETE

cfg = load_config('config/synthetic.yaml')            # origin, constellations, RINEX file, masks...
scene = Scene().add(*box([-26, -40, 0], [-6, 40, 20]), CONCRETE)     # a 20 m building west of the street
sim = GnssSimulator(cfg, scene=scene)
r = sim.epoch(1794565200.0, [0.0, 0.0, 1.5])         # UTC POSIX time, receiver ENU position [m] (phase 1)
print(r.n_usable, r.dop['hdop'])
for row in r.table():                                 # prn, az, el, state (LOS/blocked/attenuated), C/N0...
    print(row)
m = sim.measure(1794565200.0, [0.0, 0.0, 1.5])       # phase 2: paths, C/N0, pseudorange errors, WLS fix
print(m.solution.error_enu, m.solution.cov_reported)
```

`make synthetic` runs the self-contained example (street with two buildings and a tree, no bag needed).

## Reproduce the validation

```bash
make validate        # tests + synthetic example + phase 1 and 2 validation; figures in docs/figures, metrics in out/
make sensitivity     # phase 1 metrics with one parameter changed at a time (needs the urjc_campus_world checkout)
make sensitivity2    # phase 2 metrics with one parameter changed at a time (~45 min)
```

Everything `make validate` needs is in `data/`: the broadcast ephemeris and IGS rapid orbit of 2026-11-13, the
GNSS data extracted from the bags (`make extract` regenerates it from the bags), the frame definitions and the
scene built from the Gazebo world (`make scene` regenerates it).

## Time and ephemerides

The ROS nodes take the ROS clock as UTC. If it is not a date (Gazebo sim time starts at 0), the simulation runs
from *now*; `time_offset_s` shifts it explicitly (e.g. to reuse an old ephemeris file). The validation tools use
`config/urjc_validation.yaml`, which pins the ephemerides of the recordings' day (`data/rinex`) and runs offline;
`config/urjc.yaml` is the live configuration (automatic ephemerides). `python -m gnss_sim_tools.fetch_rinex DATE`
pre-downloads a day.

## Session atmosphere and true orbit/clock errors

The signals cross the atmosphere of the session (`atmosphere.*`: real hourly weather from Open-Meteo, given
values, or a per-session random draw; ionosphere = Klobuchar x a session factor or an IONEX map) and the receiver
corrects with its own models (`receiver.atmosphere.*`): the residual is truth - model, so biases change between
sequences with the weather. `ephemeris.truth: precise` uses the real broadcast orbit/clock error of each GPS
satellite (IGS rapid SP3 + CLK + ANTEX of the date) instead of a random draw. See docs/report_phase5.md.

## Configuration

`config/default.yaml` documents every key (values marked ASSUMPTION are not measured). Main ones:
`origin` (ENU origin of the scene), `constellations`, `ephemeris.rinex` (**default: none, i.e. the broadcast
ephemerides of the simulated date, today when simulating live, downloaded from the IGS/BKG data centre and cached
in `~/.cache/gnss_sim/rinex`; list files to use others**), `elevation_mask_deg` (navigation mask),
`visibility.*` (backend, cache resolution), `receiver.cn0_nominal` (C/N0 vs elevation), `receiver.atmosphere`
(residual fractions after the receiver's own corrections), `seed`.

## Scenes

- Meshes: OBJ, STL, PLY, COLLADA (`gnss_sim_core.mesh_io`), one material per triangle (concrete, glass, metal,
  vegetation, ground). Vegetation must be closed surfaces (crowns): rays cross it and accumulate foliage length.
- Point clouds (e.g. a LiDAR map): `gnss_sim_core.pointcloud.cloud_to_scene` voxelises and labels them
  (`ManualLabels` or the `HeightRoughnessSegmenter` heuristic, limitations in its docstring).
- Gazebo worlds: `python -m gnss_sim_tools.gazebo_scene world.sdf models_dir out.npz` (material rules on names).
- Public data (implemented for the URJC campus, `gnss_sim_tools.catastro_scene`): Spanish Cadastre INSPIRE building
  parts (footprint + floors above ground) extruded to the IGN normalised surface model height (MDSn, buildings and
  vegetation), one slab per storey; `scene.extrude_footprint` works for any footprint source (OSM, cadastre).
