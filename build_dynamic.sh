#!/usr/bin/env bash
# Desktop simulation build: tools + all ROS packages in src/ (sim_robot, FAST-LIVO2
# with its vikit/cv_bridge dependencies, and the vendored EGO-Planner packages).
# UAST weights and Python runtime are provisioned separately.
set -eo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")"
source /opt/ros/humble/setup.bash
export PYTHONNOUSERSITE=1
flags=$(pkg-config --cflags --libs ignition-transport11 ignition-msgs8 ignition-math6)
read -ra cxxflags <<< "$flags"
mkdir -p deps/bin
for name in move_office_target move_dynamic_obstacles; do
  c++ -O2 -std=c++17 "tools/$name.cc" -o "deps/bin/$name" "${cxxflags[@]}"
done
# FAST-LIVO2 needs the vendored Sophus, vikit, cv_bridge and livox packages.
JOBS="${JOBS:-4}" ./build.sh
