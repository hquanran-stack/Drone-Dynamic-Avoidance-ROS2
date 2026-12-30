#!/usr/bin/env bash
# Desktop simulation build. UAST weights and Python runtime are provisioned separately.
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
colcon build --merge-install --base-paths src/sim_robot --packages-select sim_robot
