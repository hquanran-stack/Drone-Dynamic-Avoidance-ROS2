#!/usr/bin/env bash
# V2 visual pursuit with UAST and lidar avoidance. The red drone follows its own scripted route.
set -eo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")"
REPO="$PWD"
PLANNER="${PLANNER:-uast}"
EGO_CONTROL="${EGO_CONTROL:-0}"
TARGET_SPEED="${TARGET_SPEED:-1.10}"
export PYTHONNOUSERSITE=1 ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-73}" ROS_LOCALHOST_ONLY=1
export PYTHONPATH="$REPO/deps/uast_runtime${PYTHONPATH:+:$PYTHONPATH}"
export IGN_PARTITION="dynamic_patrol_${ROS_DOMAIN_ID}_$UID"
source /opt/ros/humble/setup.bash
if [[ ! -r install/local_setup.bash || ! -x deps/bin/move_dynamic_obstacles || ! -x deps/bin/move_office_target ]]; then
    echo 'Build first: ./build_dynamic.sh' >&2; exit 1
fi
source install/local_setup.bash
export PYTHONPATH="$(ros2 pkg prefix ros_gz_interfaces)/local/lib/python3.10/dist-packages:$PYTHONPATH"
python3 -c "from ros_gz_interfaces.msg import Contacts"
cfg="$REPO/dynamic"
OUT_DYN="$REPO/log/patrol-$(date +%Y%m%d-%H%M%S)-$$"
export ROS_LOG_DIR="$OUT_DYN/ros"
mkdir -p "$ROS_LOG_DIR"
echo "Logs: $OUT_DYN"
echo "Domain: $ROS_DOMAIN_ID  Partition: $IGN_PARTITION"
command -v ign >/dev/null || { echo 'Gazebo Fortress is required' >&2; exit 1; }
# A relocated Gazebo (e.g. a sysroot prefix) needs its GUI plugin and Qt search
# paths exported explicitly; normally the system package sets these itself.
ign_prefix=$(cd "$(dirname "$(readlink -f "$(command -v ign)")")/.." && pwd)
ign_gui="$ign_prefix/lib/x86_64-linux-gnu/ign-gazebo-6/plugins/gui"
ign_gui_plugins="$ign_prefix/lib/x86_64-linux-gnu/ign-gui-6/plugins"
if [[ -d "$ign_gui" && -z "${IGN_GUI_PLUGIN_PATH:-}" ]]; then
    export IGN_GUI_PLUGIN_PATH="$ign_gui:$ign_gui_plugins"
    export IGN_GAZEBO_GUI_PLUGIN_PATH="$ign_gui"
    if [[ -d "$ign_prefix/share/ignition/ignition-gazebo6/gui" ]]; then
        export IGN_GAZEBO_GUI_CONFIG_PATH="$ign_prefix/share/ignition/ignition-gazebo6/gui"
    fi
    if [[ -d "$ign_prefix/lib/x86_64-linux-gnu/qt5/qml" ]]; then
        export QML2_IMPORT_PATH="$ign_gui:$ign_gui_plugins:$ign_prefix/lib/x86_64-linux-gnu/qt5/qml${QML2_IMPORT_PATH:+:$QML2_IMPORT_PATH}"
    fi
    if [[ -d "$ign_prefix/lib/x86_64-linux-gnu/qt5/plugins" ]]; then
        export QT_PLUGIN_PATH="$ign_prefix/lib/x86_64-linux-gnu/qt5/plugins${QT_PLUGIN_PATH:+:$QT_PLUGIN_PATH}"
    fi
fi
for p in ros_gz_sim ros_gz_bridge nav2_bringup nav2_planner nav2_controller nav2_bt_navigator nav2_behaviors nav2_lifecycle_manager rviz2 fast_livo; do
    ros2 pkg prefix "$p" >/dev/null
done
if [[ "$PLANNER" == ego ]]; then
    for p in ego_planner quadrotor_msgs; do ros2 pkg prefix "$p" >/dev/null; done
else
    PLANNER=uast
fi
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
OPTIONAL_PIDS=()
cleanup() {
  trap - EXIT INT TERM
  for pid in "${PIDS[@]}" "${OPTIONAL_PIDS[@]}"; do kill -INT -- "-$pid" 2>/dev/null || true; done
  sleep 3
  for pid in "${PIDS[@]}" "${OPTIONAL_PIDS[@]}"; do kill -TERM -- "-$pid" 2>/dev/null || true; done
  sleep 1
  for pid in "${PIDS[@]}" "${OPTIONAL_PIDS[@]}"; do kill -KILL -- "-$pid" 2>/dev/null || true; done
  wait || true
}
trap cleanup EXIT
trap 'exit 130' INT TERM
echo "[drone-viz] Starting Gazebo GUI + tracker drone + 5 gates + H pad + 5 dynamic obstacles..."
sim_args=(world:=indoor_office_dynamic.sdf vehicle:=drone)
if [[ "$PLANNER" == ego ]]; then
  # EGO plans and is shown in RViz.  It only gets the velocity handoff when
  # EGO_CONTROL=1; the default remains UAST flight control because EGO's
  # close-range tracking and moving-obstacle handoff are still experimental.
  sim_args+=(follow_z:=true uast_max_speed:="${UAST_MAX_SPEED:-3.00}" proximity_guard:=true max_flight_height:="${MAX_FLIGHT_HEIGHT:-4.00}" uast_model:="$REPO/tools/office-uast.onnx")
  if [[ "$EGO_CONTROL" == 1 ]]; then
    sim_args+=(navigation_z:=true ego_assist:=true)
  fi
else
  sim_args+=(follow_z:=true uast_max_speed:="${UAST_MAX_SPEED:-3.00}" proximity_guard:=true max_flight_height:="${MAX_FLIGHT_HEIGHT:-4.00}" uast_model:="$REPO/tools/office-uast.onnx")
fi
setsid ros2 launch sim_robot sim.launch.py "${sim_args[@]}" \
  software_rendering:=false gui:=true gui_gpu:=false \
  dynamic_obstacles:=true dynamic_mode:="${DYNAMIC_MODE:-patrol}" dynamic_speed_scale:="${DYNAMIC_SPEED_SCALE:-0.85}" \
  >"$OUT_DYN/drone_sim.log" 2>&1 &
PIDS+=($!)

# Evaluation only. Pose_V contains both drones and all obstacles in one physics snapshot.
contacts=()
for craft in tracker target; do
  for part in 0 1 2; do
    model=office_tracker_drone/link/base_link
    if [[ $craft == target ]]; then model=office_moving_target/link/body; fi
    contacts+=("/world/indoor_office/model/$model/sensor/${craft}_contact_$part/contact@ros_gz_interfaces/msg/Contacts[gz.msgs.Contacts")
  done
done
setsid ros2 run ros_gz_bridge parameter_bridge "${contacts[@]}" \
  '/world/indoor_office/dynamic_pose/info@tf2_msgs/msg/TFMessage[ignition.msgs.Pose_V' \
  >"$OUT_DYN/contact_bridge.log" 2>&1 &
PIDS+=($!)

setsid python3 "$REPO/tools/monitor_follow.py" "$OUT_DYN" --ros-args -p use_sim_time:=true \
  >"$OUT_DYN/monitor.log" 2>&1 &
PIDS+=($!)

echo "[drone-viz] Starting FAST-LIVO2 mapping (MID-360-like 40-line lidar)..."
setsid ros2 launch sim_robot fastlivo2.launch.py vehicle:=drone \
  >"$OUT_DYN/drone_fastlivo.log" 2>&1 &
PIDS+=($!)

# Wait briefly for the Gazebo world server.  Start the target controller
# before the model exists: it commands the hover point as soon as the target
# appears, so the aircraft does not free-fall while the spawner starts.
# The target is spawned 0.4 m above its hover point because the multicopter
# motors take a moment to spin up; it settles to 1.60 m without touching down.
sleep 4
echo "[drone-viz] Starting target controller and spawning target drone on the low office loop..."
setsid "$REPO/deps/bin/move_office_target" office drone variable continuous "$TARGET_SPEED" \
  >>"$OUT_DYN/drone_target.log" 2>&1 &
PIDS+=($!)

timeout 25 ros2 run ros_gz_sim create \
  -world indoor_office -file "${TARGET_SDF:-$REPO/tools/office-target-drone.sdf}" \
  -name office_moving_target -x -2.40 -y -1.20 -z 2.00 \
  >>"$OUT_DYN/drone_target.log" 2>&1

# Target ground truth is for evaluation only; the tracker uses the RGB-D camera measurement.
setsid ros2 run ros_gz_bridge parameter_bridge \
  '/office_demo/target_truth@geometry_msgs/msg/PoseStamped[ignition.msgs.Pose' \
  >"$OUT_DYN/drone_target_truth.log" 2>&1 &
PIDS+=($!)

NAV2_PARAMS_DEFAULT=$(ros2 pkg prefix nav2_bringup)/share/nav2_bringup/params/nav2_params.yaml
OFFICE_PARAMS=$(ros2 pkg prefix sim_robot)/share/sim_robot/config/office_nav2.yaml
DRONE_PARAMS=$(ros2 pkg prefix sim_robot)/share/sim_robot/config/office_nav2_drone.yaml
OVERRIDE_PARAMS="$cfg/drone_nav2_override.yaml"
BT_XML="$cfg/dynamic_follow_bt.xml"

echo "[drone-viz] Starting Nav2 stack (drone profile + recovery BT)..."
setsid ros2 run nav2_controller controller_server --ros-args \
  -r cmd_vel:=/office_demo/nav_cmd_vel \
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
  -r cmd_vel:=/office_demo/nav_cmd_vel \
  --params-file "$NAV2_PARAMS_DEFAULT" --params-file "$OFFICE_PARAMS" \
  --params-file "$DRONE_PARAMS" --params-file "$OVERRIDE_PARAMS" \
  >"$OUT_DYN/drone_behavior.log" 2>&1 &
PIDS+=($!)

setsid ros2 run nav2_bt_navigator bt_navigator --ros-args \
  -r goal_update:=/office_demo/follow_goal \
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

echo "[drone-viz] Starting RViz2 (Nav2/costmap view)..."
setsid rviz2 -d "$cfg/dynamic-nav2.rviz" --ros-args -p use_sim_time:=true \
  >"$OUT_DYN/drone_rviz.log" 2>&1 &
PIDS+=($!)
if [[ "${FASTLIVO_RVIZ:-1}" == 1 ]]; then
  echo "[drone-viz] Starting FAST-LIVO2 fusion view (/cloud_registered RGB + /path)..."
  setsid rviz2 -d "$REPO/tools/fastlivo2-fusion.rviz" --ros-args -p use_sim_time:=true \
    >"$OUT_DYN/drone_rviz_fusion.log" 2>&1 &
  PIDS+=($!)
fi

echo "[drone-viz] Starting RGB-D target detector (YOLO weights if present, red-body fallback otherwise)..."
detector_args=(--headless)
if [[ "${SHOW_DETECTION:-1}" == 1 ]]; then detector_args=(); fi
if [[ "${SAVE_DETECTION:-0}" == 1 ]]; then detector_args+=(--save-frames "$OUT_DYN/detections"); fi
if [[ -n "${DRONE_WEIGHTS:-}" ]]; then
  [[ -r "$DRONE_WEIGHTS" ]] || { echo "Missing detector: $DRONE_WEIGHTS" >&2; exit 1; }
  detector_args+=(--drone-weights "$DRONE_WEIGHTS")
fi
setsid python3 "$REPO/tools/office_target_range.py" --target drone --vehicle drone \
  --reliable-rgbd "${detector_args[@]}" --uast-mask \
  >"$OUT_DYN/drone_target_range.log" 2>&1 &
PIDS+=($!)

echo "[drone-viz] Starting visual target follower through dynamic obstacles & gates..."
follower_remap=()
if [[ "$PLANNER" == ego ]]; then
  # Keep the two /cmd_vel publishers separate: EGO bridge publishes /cmd_vel,
  # target_follower publishes its UAST velocity on follower_cmd_vel instead.
  follower_remap=(-r cmd_vel:=/office_demo/follower_cmd_vel)
fi
setsid ros2 run sim_robot target_follower --ros-args "${follower_remap[@]}" -p use_sim_time:=true \
  -p follow_distance:=1.40 -p target_timeout:=0.8 -p search_on_loss:=true \
  -p bounded_recovery:=true -p use_uast:=true -p mission:=false -p search_bearing_deg:=-80.0 -p land_after_m:=30.0 \
  >"$OUT_DYN/drone_follower.log" 2>&1 &
PIDS+=($!)

if [[ "$PLANNER" == ego ]]; then
  EGO_PARAMS="$(ros2 pkg prefix sim_robot)/share/sim_robot/config/ego_planner.yaml"
  if [[ "$EGO_CONTROL" == 1 ]]; then
    echo "[drone-viz] Starting EGO-Planner 3D local planner (experimental control handoff)..."
  else
    echo "[drone-viz] Starting EGO-Planner 3D local planner (advisory; UAST controls)..."
  fi
  setsid ros2 launch sim_robot ego_planner.launch.py params_file:="$EGO_PARAMS" \
    >"$OUT_DYN/drone_ego.log" 2>&1 &
  OPTIONAL_PIDS+=($!)
  setsid ros2 run sim_robot ego_bridge --ros-args -p use_sim_time:=true -p position_gain:="${EGO_POSITION_GAIN:-0.0}" \
    >"$OUT_DYN/drone_ego_bridge.log" 2>&1 &
  OPTIONAL_PIDS+=($!)
fi

echo "Follow progress: tail -f $OUT_DYN/drone_follower.log"
wait -n "${PIDS[@]}"
