# 用 FAST-LIVO2 位姿飞控（`/odom`）

此前的仿真里，追踪机的飞控、目标跟踪和 Nav2 都在用 Gazebo `OdometryPublisher` 直接从物理引擎读出的 `/wheel_odom`。那是**真值**，拿它闭环等于用标准答案自测——飞控换到实机后没有任何保证。本改动把控制链路的定位换成 FAST-LIVO2 的在线估计：

| 用途 | 话题 / 来源 |
| --- | --- |
| 飞控定位（`flight_velocity`） | `/odom`（`livo_localization` 发布） |
| 目标跟踪与门框（`target_follower`、`flight_velocity` 的 TF 查询） | TF `odom -> base_link`（`livo_localization` 广播） |
| Nav2（无人机参数 `office_nav2_drone.yaml`） | `odom_topic: /odom` |
| EGO 桥接（`ego_bridge` / `ego_planner.launch.py`） | `/odom` |
| 评估、监控、回放 | `/wheel_odom`、`/ground_truth_tf`、`/ground_truth`（**仅评估**） |

`sim.launch.py` 在 `vehicle:=drone` 时不再把 `/wheel_odom_tf` 映射到 `/tf`，而是改名为 `/ground_truth_tf`，避免和 LIVO 的 `odom -> base_link` 冲突；`/wheel_odom` 话题本身保留，供监控脚本比较误差。

## 新增节点：`livo_localization`

`src/sim_robot/sim_robot/livo_localization.py`

FAST-LIVO2 的 `/aft_mapped_to_init` 不能直接给飞控用，原因有三：

1. 位姿在它自己的 `camera_init` 坐标系里，和任务地图的 `odom` 坐标系不重合；
2. `twist` 字段为空（飞控要用它算水平速度和偏航角速度）；
3. 只有 10 Hz（雷达帧率），而且启动后要等 IMU 初始化 + 重力对齐稳定。

节点做的事：

- **静止窗口**：从第一帧 LIVO 位姿开始约 2 s 内，要求位置和姿态都不动（位置容差 0.06 m、姿态容差 0.06 rad）。如果不稳（例如重力对齐刚跳变、飞机在动），窗口重新计时；始终没稳就一直不输出。这段期间飞控收不到 `/odom`，不会起飞。
- **一次性对齐**：窗口稳定后，用已知起飞位姿（`initial_x/y/z/yaw`，由 `sim.launch.py` 传入起飞垫坐标 `-6.5, -3.5, 0.13, 0`）和当前 LIVO 位姿求固定变换 `T_odom_camera_init = T_odom_body0 * inv(T_livo_body)`，锁存后**不再更新**。这是“告诉定位器车停在哪”的初始位姿设置（和在地图上点初始位置同性质），不是逐帧真值修正；**起飞后的漂移、跳变会原样进入 `/odom`**。
- **转发 `/odom`**：每个 LIVO 位姿乘以固定变换，发布 `nav_msgs/Odometry`（`frame_id: odom`、`child_frame_id: base_link`）。`twist` 由相邻位姿差分再变换到机体系得到，带 0.5 的指数平滑；时间间隔异常（≤0 或 >0.35 s）时跳过一次差分，不跨大间隙求导。
- **广播 TF**：同一时间戳广播 `odom -> base_link`，供 `target_follower` 和 Nav2 使用。
- **失效行为**：LIVO 断流超过 0.6 s 会告警；飞控的定位新鲜度检查（0.4 s）会让它输出零速度（悬停），**不会退回真值**。
- **仿真重置**：时间戳倒退时清掉对齐和速度状态，重新等静止窗口。

### 已知假设与代价

- **依赖起飞点已知**：当前 `initial_*` 是 `sim.launch.py` 里的起飞垫坐标。实机上应是起飞前设定的初始位姿；如果放在未知位置，应改成用地图/地标初始化。
- **10 Hz 定位**：飞控 20 Hz 控制周期里最多 100 ms 没有新定位；快速机动和门框扫描依赖 TF 插值，短停或抖动会比 50 Hz 真值更明显。
- **z 向噪声**：短测中悬停阶段 LIVO 的高度与真值瞬态偏差约 ±0.1 m（XY 约 1 cm 量级）。
- **启动慢**：LIVO 要先做 IMU 初始化，再等 2 s 静止窗口；期间飞控不输出，飞机停在起飞垫上（短测地面接触发生在这一段）。
- **只做了短测**：见下面“实测”，还没有重跑完整验收矩阵，不能宣称跟踪/避障指标和原真值基线持平或更好。

## 实测（2026-12-31，临时隔离环境）

测试使用独立 ROS_DOMAIN_ID、无界面软件渲染的 Gazebo，复用本机已构建的 fast_livo 等包，只把 `sim_robot` 换成新代码；不是仓库标准的带 GUI/GPU 跑法。

### 单元测试

`src/sim_robot/test/test_livo_localization.py`，5 个用例全过：静止窗口未满不输出、移动流不对齐、已知起飞位姿对齐正确、差分 twist（线速度 1 m/s、偏航 0.4 rad/s）、时间倒退重置。

### 悬停短测

`indoor_office.sdf` 静态场景，只有 `sim.launch.py`（drone）+ `fastlivo2.launch.py`，飞控无 UAST 模型，10.8 s：

- LIVO 对齐日志：启动后约 9 s 完成对齐（含 FAST-LIVO2 自身初始化和 2 s 静止窗口）。
- `/odom` 收到 107 帧（约 8.9 Hz）。
- 飞机稳定在高度约 0.68 m；LIVO `/odom` 相对真值 `/wheel_odom`：XY 误差均值 1.1 cm、最大 3.7 cm；高度误差均值 -1.3 cm，瞬态范围 -12.1～+10.9 cm。

### 动态追踪短跑（84.4 s）

`run_dynamic.sh` 同等流程（无界面、软件渲染、脚本 110 s 强制结束），UAST + 全部门框/动态障碍/三维守护打开：

- 飞控日志显示仅依赖 `/odom` 完成了起飞、跟飞、过门和避障；`/odom` 对齐后全程没有切回真值。
- `flight.csv` 1710 条样本，TRACKING / REACQUIRING / SEARCHING 均出现，视觉测量 543 条，动态避障让行 7 次。
- 接触：仅追踪机与地垫 3 次（0.07 s、3.41 s、4.41 s，均为等待 LIVO 对齐/起飞阶段的脚架接触），**没有与行人、箱子、门或目标机的接触**。
- 追踪机对动态障碍的最小包围净空：`dyn_ped_east` 0.304 m，其余均 ≥ 0.476 m（`dyn_box_west` 0.476、`dyn_ped_west` 0.676、`dyn_box_doorway` 0.773）。
- 问题是跟踪连续性：TRACKING 与 REACQUIRING 频繁来回切换。该短跑没有同环境真值基线对照，不能判断是 LIVO 10 Hz/延迟、起步等待，还是软件渲染下帧率造成的；需要重跑完整矩阵做 A/B。

## 复跑

正常入口不变：

```bash
./run_dynamic.sh          # 飞控/Nav2/跟踪默认使用 LIVO /odom
```

检查定位是否接管：

```bash
ros2 topic hz /odom                          # 应接近 10 Hz
ros2 run tf2_ros tf2_echo odom base_link     # 应与 /wheel_odom 接近但会漂移
```

日志里会出现 `LIVO aligned after 2.0s stationary window; ground-truth odometry is no longer used for control`。若没有这句、且 `/odom` 无输出，先看 `drone_fastlivo.log` 是否完成 `IMU Initials` / `Gravity Alignment Finished`，以及飞机是否在静止窗口内被移动。
