#!/bin/bash
# Builds, in the colcon workspace that contains this repository, the robot's own GNSS stack on ROS 2 Rolling so that
# the simulated receiver can be driven by the real driver:
#   KumarRobotics ublox (v2.3.0 vendored in summitXL), the summitXL ntrip_client, robotnik_common, robot_bringup,
#   plus rtcm_msgs and nmea_msgs (not released for Rolling here) and asio (header only; no libasio-dev).
# The robot repo is linked, not modified: Rolling dropped the tf2 *.h headers, provided by compat_include.
#   usage: third_party/setup_driver_ws.sh <path to summitXL checkout> [workspace root, default ../..]
set -e
HERE=$(cd "$(dirname "$0")" && pwd)
SXL=${1:?path to the summitXL repository}
WS=${2:-$(cd "$HERE/../../.." && pwd)}
P=$SXL/nuc/robot_packages
mkdir -p "$WS/src/ext" && cd "$WS/src/ext"
for p in "$P/sensors/ublox" "$P/sensors/ntrip_client" "$P/others/robotnik_common" "$P/robot_bringup"; do   # asio: found in this repo (third_party/asio)
  ln -sfn "$p" .
done
[ -d rtcm_msgs ] || git clone -q --depth 1 https://github.com/tilk/rtcm_msgs.git
[ -d nmea_msgs ] || git clone -q --depth 1 -b ros2 https://github.com/ros-drivers/nmea_msgs.git
cd "$WS"
source /opt/ros/${ROS_DISTRO:-rolling}/setup.bash
colcon build --packages-up-to robotnik_common ntrip_client rtcm_msgs nmea_msgs ublox_msgs asio
source install/setup.bash
colcon build --packages-select ublox_gps --cmake-args -DCMAKE_BUILD_TYPE=Release \
  "-DCMAKE_CXX_FLAGS=-isystem $WS/install/asio/include -isystem $HERE/compat_include"
colcon build --packages-select robot_bringup gnss_sim_ros --symlink-install
