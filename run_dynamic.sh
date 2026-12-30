#!/usr/bin/env bash
# Dynamic Nav2 patrol. The red drone follows its own scripted route.
set -eo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")"
REPO="$PWD"
export PYTHONNOUSERSITE=1 ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-73}" ROS_LOCALHOST_ONLY=1
export IGN_PARTITION="dynamic_patrol_${ROS_DOMAIN_ID}_$UID"
source /opt/ros/humble/setup.bash
if [[ ! -r install/local_setup.bash || ! -x deps/bin/move_dynamic_obstacles || ! -x deps/bin/move_office_target ]]; then
    echo 'Build first: ./build_dynamic.sh' >&2; exit 1
fi
source install/local_setup.bash
cfg="$REPO/dynamic"
OUT_DYN="$REPO/log/patrol-$(date +%Y%m%d-%H%M%S)-$$"
export ROS_LOG_DIR="$OUT_DYN/ros"
mkdir -p "$ROS_LOG_DIR"
echo "Logs: $OUT_DYN"
echo "Domain: $ROS_DOMAIN_ID  Partition: $IGN_PARTITION"
command -v ign >/dev/null || { echo 'Gazebo Fortress is required' >&2; exit 1; }
for p in ros_gz_sim ros_gz_bridge nav2_bringup nav2_planner nav2_controller nav2_bt_navigator nav2_behaviors nav2_lifecycle_manager rviz2; do
    ros2 pkg prefix "$p" >/dev/null
done
if [[ "$(ros2 pkg prefix sim_robot)" != "$REPO/install" ]]; then
    echo 'Unexpected sim_robot workspace. Open a clean shell.' >&2; exit 1
fi
if [[ "${1:-}" == --check ]]; then
    ros2 launch sim_robot sim.launch.py --show-args | grep -E 'world|dynamic_|vehicle'
    exit 0
fi
topics=$(ros2 topic list --no-daemon --spin-time 1)
if grep -Eq '^/(clock|cmd_vel|office_tracker_drone/cmd_vel|ground_truth)$' <<<"$topics"; then
    echo 'Active simulation, robot or player on this ROS domain. Stop it before starting the patrol.' >&2
    exit 1
fi
PIDS=()
cleanup() {
  trap - EXIT INT TERM
  for pid in "${PIDS[@]}"; do kill -INT -- "-$pid" 2>/dev/null || true; done
  sleep 3
  for pid in "${PIDS[@]}"; do kill -TERM -- "-$pid" 2>/dev/null || true; done
  sleep 1
  for pid in "${PIDS[@]}"; do kill -KILL -- "-$pid" 2>/dev/null || true; done
  wait || true
}
trap cleanup EXIT
trap 'exit 130' INT TERM
echo "[drone-viz] Starting Gazebo GUI + tracker drone + 5 gates + H pad + 5 dynamic obstacles..."
setsid ros2 launch sim_robot sim.launch.py \
  world:=indoor_office_dynamic.sdf vehicle:=drone \
  follow_z:=false software_rendering:=false gui:=true gui_gpu:=false \
  dynamic_obstacles:=true dynamic_mode:="${DYNAMIC_MODE:-patrol}" dynamic_speed_scale:="${DYNAMIC_SPEED_SCALE:-0.85}" \
  >"$OUT_DYN/drone_sim.log" 2>&1 &
PIDS+=($!)

# Wait briefly for Gazebo world server, then spawn the red target drone and fly it through the gates
sleep 4
echo "[drone-viz] Spawning red target drone flying extended gate route..."
timeout 25 ros2 run ros_gz_sim create \
  -world indoor_office -file "$REPO/tools/office-target-drone.sdf" \
  -name office_moving_target -x -3.27 -y -3.16 -z 0.96 \
  >>"$OUT_DYN/drone_target.log" 2>&1

setsid "$REPO/deps/bin/move_office_target" extended drone variable continuous 0.85 \
  >>"$OUT_DYN/drone_target.log" 2>&1 &
PIDS+=($!)

NAV2_PARAMS_DEFAULT=$(ros2 pkg prefix nav2_bringup)/share/nav2_bringup/params/nav2_params.yaml
OFFICE_PARAMS=$(ros2 pkg prefix sim_robot)/share/sim_robot/config/office_nav2.yaml
DRONE_PARAMS=$(ros2 pkg prefix sim_robot)/share/sim_robot/config/office_nav2_drone.yaml
OVERRIDE_PARAMS="$cfg/drone_nav2_override.yaml"
BT_XML="$cfg/dynamic_recovery_bt.xml"

echo "[drone-viz] Starting Nav2 stack (drone profile + recovery BT)..."
setsid ros2 run nav2_controller controller_server --ros-args \
  --params-file "$NAV2_PARAMS_DEFAULT" --params-file "$OFFICE_PARAMS" \
  --params-file "$DRONE_PARAMS" --params-file "$OVERRIDE_PARAMS" \
  >"$OUT_DYN/drone_controller.log" 2>&1 &
PIDS+=($!)

setsid ros2 run nav2_planner planner_server --ros-args \
  --params-file "$NAV2_PARAMS_DEFAULT" --params-file "$OFFICE_PARAMS" \
  --params-file "$DRONE_PARAMS" --params-file "$OVERRIDE_PARAMS" \
  >"$OUT_DYN/drone_planner.log" 2>&1 &
PIDS+=($!)

setsid ros2 run nav2_behaviors behavior_server --ros-args \
  --params-file "$NAV2_PARAMS_DEFAULT" --params-file "$OFFICE_PARAMS" \
  --params-file "$DRONE_PARAMS" --params-file "$OVERRIDE_PARAMS" \
  >"$OUT_DYN/drone_behavior.log" 2>&1 &
PIDS+=($!)

setsid ros2 run nav2_bt_navigator bt_navigator --ros-args \
  --params-file "$NAV2_PARAMS_DEFAULT" --params-file "$OFFICE_PARAMS" \
  --params-file "$DRONE_PARAMS" --params-file "$OVERRIDE_PARAMS" \
  -p default_nav_to_pose_bt_xml:="$BT_XML" \
  >"$OUT_DYN/drone_bt.log" 2>&1 &
PIDS+=($!)

setsid ros2 run nav2_lifecycle_manager lifecycle_manager --ros-args \
  -r __node:=lifecycle_manager_navigation \
  -p use_sim_time:=true -p autostart:=true \
  -p node_names:="['controller_server','planner_server','behavior_server','bt_navigator']" \
  >"$OUT_DYN/drone_lifecycle.log" 2>&1 &
PIDS+=($!)

echo "[drone-viz] Starting RViz2..."
setsid rviz2 -d "$cfg/dynamic-nav2.rviz" --ros-args -p use_sim_time:=true \
  >"$OUT_DYN/drone_rviz.log" 2>&1 &
PIDS+=($!)

echo "[drone-viz] Starting autonomous drone patrol through dynamic obstacles & gates..."
setsid python3 "$cfg/drone_patrol.py" \
  >"$OUT_DYN/drone_patrol.log" 2>&1 &
PIDS+=($!)

echo "Follow progress: tail -f $OUT_DYN/drone_patrol.log"
wait -n "${PIDS[@]}"
