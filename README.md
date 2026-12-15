# gnss_sim: a geometric GNSS measurement simulator for indoor/outdoor robots

Given the receiver position, the time and a 3D model of the surroundings, `gnss_sim` computes what a GNSS receiver
would see: satellites in line of sight, blocked or behind foliage, their nominal C/N0, atmospheric delays and the
dilution of precision. Phase 2 (in progress) adds single-bounce reflections, NLOS bias, code multipath through a
DLL model, foliage attenuation and a receiver position solution with its reported covariance.

Status: **phase 1 done** (geometry, visibility, atmosphere, DOP, validation against real recordings).
See [`docs/report_phase1.md`](docs/report_phase1.md) (Spanish) and [`docs/PROGRESS.md`](docs/PROGRESS.md).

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
make test                                              # 35 tests
```

ROS 2 node (Rolling):

```bash
cd <colcon ws> && colcon build --packages-select gnss_sim_ros
source install/setup.bash
export PYTHONPATH=<repo>/gnss_sim_core:<venv>/lib/python3.X/site-packages:$PYTHONPATH   # core + pip deps
ros2 launch gnss_sim_ros gnss_sim.launch.py config:=<repo>/config/urjc.yaml \
  scene:=<repo>/data/urjc/urjc_scene.npz pose_source:=tf scene_frame:=world antenna_frame:=gps_link
```

It publishes `~/satellites` (`diagnostic_msgs/DiagnosticArray`: one status per satellite with azimuth, elevation,
state, foliage length, nominal C/N0, usable; plus a summary with the DOPs) and `~/truth` (antenna position). The
`sensor_msgs/NavSatFix` with the simulated solution comes with phase 2.

## Minimal example

```python
from gnss_sim_core import GnssSimulator, load_config
from gnss_sim_core.scene import Scene, box, CONCRETE

cfg = load_config('config/synthetic.yaml')            # origin, constellations, RINEX file, masks...
scene = Scene().add(*box([-26, -40, 0], [-6, 40, 20]), CONCRETE)     # a 20 m building west of the street
sim = GnssSimulator(cfg, scene=scene)
r = sim.epoch(1794565200.0, [0.0, 0.0, 1.5])         # UTC POSIX time, receiver ENU position [m]
print(r.n_usable, r.dop['hdop'])
for row in r.table():                                 # prn, az, el, state (LOS/blocked/attenuated), C/N0...
    print(row)
```

`make synthetic` runs the self-contained example (street with two buildings and a tree, no bag needed).

## Reproduce the validation

```bash
make validate        # tests + synthetic example + phase 1 validation; figures in docs/figures, metrics in out/
make sensitivity     # phase 1 metrics with one parameter changed at a time (needs the urjc_campus_world checkout)
```

Everything `make validate` needs is in `data/`: the broadcast ephemeris and IGS rapid orbit of 2026-11-13, the
GNSS data extracted from the bags (`make extract` regenerates it from the bags), the frame definitions and the
scene built from the Gazebo world (`make scene` regenerates it).

## Configuration

`config/default.yaml` documents every key (values marked ASSUMPTION are not measured). Main ones:
`origin` (ENU origin of the scene), `constellations`, `ephemeris.rinex`, `elevation_mask_deg` (navigation mask),
`visibility.*` (backend, cache resolution), `receiver.cn0_nominal` (C/N0 vs elevation), `receiver.atmosphere`
(residual fractions after the receiver's own corrections), `seed`.

## Scenes

- Meshes: OBJ, STL, PLY, COLLADA (`gnss_sim_core.mesh_io`), one material per triangle (concrete, glass, metal,
  vegetation, ground). Vegetation must be closed surfaces (crowns): rays cross it and accumulate foliage length.
- Point clouds (e.g. a LiDAR map): `gnss_sim_core.pointcloud.cloud_to_scene` voxelises and labels them
  (`ManualLabels` or the `HeightRoughnessSegmenter` heuristic, limitations in its docstring).
- Gazebo worlds: `python -m gnss_sim_tools.gazebo_scene world.sdf models_dir out.npz` (material rules on names).
- Not implemented, documented option: OSM / Catastro footprints extruded with heights, and PNOA LiDAR (IGN)
  classified points for the vegetation (class 3-5) through `cloud_to_scene`.
