# Drone Dynamic Avoidance ROS 2 · V2

> 当前版本（2026-12-31）使用自训 YOLO v3 检测（[说明](docs/yolo-v3.md)，`SHOW_DETECTION=1` 默认显示检测窗口）、低空平滑目标环线、高低/圆形混合门和通用三维包络守卫；本轮 GIF、难点、失败尝试、技术细节和未解决问题见 [docs/validation-2026-12-31.md](docs/validation-2026-12-31.md)。下文 V2/V3 条目保留历史说明。

Ubuntu 22.04、ROS 2 Humble、Gazebo Fortress 下的双无人机动态跟飞仿真。红色目标机沿脚本环线穿过办公室，追踪机用前视 RGB-D 做视觉跟踪，并结合 UAST 策略、MID-360 风格激光雷达的局部避障、上下方深度、通用三维包络和门框约束飞行。场景包含三个移动箱、两名行人和六扇门（低/高方门与圆形环门）。仿真同时运行 FAST-LIVO2 与可选的 EGO-Planner 三维局部规划；追踪机的飞控、跟踪与 Nav2 定位已改用 FAST-LIVO2 输出的 `/odom`（经 `livo_localization` 对齐到 odom 坐标系），Gazebo 真值 `/wheel_odom` 只保留给评估/监控。仅用于仿真。通俗版的系统流程图（整体流程、跟丢后怎么办、避障优先级）见 [docs/FLOWCHART.md](docs/FLOWCHART.md)。

## 演示

### 2026-12-31 当前版本：低空平滑环线 + 高低混合门 + 通用三维守卫

![2026-12-31 Gazebo 场景：目标机、追踪机、圆环门与高低方门](docs/demo-2026-12-31/gazebo.jpg)

- **目标机航线**：0.45 m 采样的闭合平滑环线，高度 1.60 m；直道约 1.45 m/s、急弯按曲率降到约 0.93 m/s，默认 `TARGET_SPEED=1.10` 时移动平均约 1.33–1.35 m/s。目标机无避障，环线本身避开墙、柱、门框与行人。`run_dynamic.sh` 在生成目标机前先启动其控制器，生成高度 2.0 m：旋翼起转时短暂下沉，随后稳定在 1.60 m 悬停约 9 s 等追踪机起飞接近再起步。最终两轮 `loop_pilot13`/`demo_final` 中目标机零接触（含起飞）。
- **六扇门**：`doorway`、`practice` 为低方门（开口约 0.16–1.88 m）；`north`、`annex_entry` 为升高方门（开口约 1.12–2.80 m）；`east`、`annex_workshop` 为大圆环门（内半径 1.15 m，开口约 0.70–3.00 m）。`doorway`、`practice`、`east`、`north` 四扇在目标航线上。
- **通用三维守卫**：前向深度按机体系扫掠盒检查所有点（上下左右都算，目标机单独排除），不依赖门识别；低障碍（如行人头顶、桌沿）只阻止下降和阻止直接压上去，不阻止正常越障。另加"低障碍只拦下降、不拦越障"的高度保护，修复了目标重捕下降时压到门梁的问题。
- **动态余量**：安全半径 0.42 m、额外 buffer 0.28 m、近距离惩罚阈值 0.36 m、预测前视 2.4 m × 1.15 m。最终两轮追踪机对五个动态障碍的保守净空最小 0.50 m（`loop_pilot13`）/ 0.59 m（`demo_final`），目标机对动态障碍最小 0.30 m，均无接触；`loop_pilot12`（中间实验）曾出现 0.06 m 低净空和一次目标机撞 `wall_alcove`，最终配置已回退避开。
- **丢失与重捕**：目标丢失后按最后速度外推最长约 6 s，并沿目标最近 6 s 轨迹绕障追赶；重捕阶段最大水平速度 2.2 m/s；目标机绕柱/绕墙后不再停在原地扫描。
- **检测置信度**：按用户要求，YOLO 置信度**低于 0.50 的检测完全忽略**：不发布 `target_relative`、不进 UAST 掩膜、不发布方位提示；飞控侧 `MIN_IMAGE_CONFIDENCE=0.50`，也不拿它转头或判定丢失。严格过滤后跟踪率从 `loop_pilot11` 的 0.899 降到最终两轮的 0.622/0.626，初始锁定变慢、长丢失增加；这是当前未解决的代价。
- **门控**：默认关闭低门强制对齐（`gate_passage=false`）；门框由通用三维包络、上梁安全带和垂直守卫处理，避免追踪机卡在门前（`loop_pilot10` 曾在 practice 门前卡约 8 s，`loop_pilot11` 关闭后不再出现）。

完整 12 轮多相位 × 多速度矩阵**尚未在最终代码上重跑**（时间原因）；本轮完成了 phase 0.5 / 障碍速度 0.85 的 `loop_pilot13`、`demo_final` 两轮代表验证，并与旧版 baseline 12 轮和 `loop_pilot11` 对比。难点、失败尝试、技术细节、对比表和未解决问题见 [docs/validation-2026-12-31.md](docs/validation-2026-12-31.md)，原始数据见 [docs/demo-2026-12-31/](docs/demo-2026-12-31/)。

**最终代码跑次 `demo_final` 的 GIF**（phase 0.5 / 障碍速度 0.85）

![目标起步与西侧环线](docs/demo-2026-12-31/follow-start.gif)

![中央门洞、南弧与圆环门附近](docs/demo-2026-12-31/follow-gate.gif)

![东侧绕柱与北侧返程](docs/demo-2026-12-31/follow-end.gif)

![YOLO 检测窗口](docs/demo-2026-12-31/detection.gif)

该跑次跟踪率 0.626，GIF 中的 `REACQUIRING` / `NO FIX` 段落是真实状态（严格 50% 过滤 + 北高门上方越障后目标脱离视野），不是剪辑；对应 [flight.csv](docs/demo-2026-12-31/flight.csv)、[summary.json](docs/demo-2026-12-31/summary.json) 和 [对比表](docs/demo-2026-12-31/validation-comparison.md)。

### 2026-12-30 高度上限 + 门框三维避障（历史）

GitHub README 不支持内嵌 webm/mp4；下面 **GIF 直接自动循环播放**，无需下载。高清完整视频在 GIF 下方。

**起步：前视相机 + FAST-LIVO2 彩色融合**

![起步：前视相机与彩色融合](docs/demo-2026-12-30/follow-early.gif)

**第一门越障**

![第一门越障](docs/demo-2026-12-30/gate-fast.gif)

**FAST-LIVO2 彩色融合 + 前视相机**

![FAST-LIVO2 彩色融合与相机](docs/demo-2026-12-30/fastlivo2-fusion.gif)

**越门后目标捕获**

![越门后目标捕获](docs/demo-2026-12-30/fusion-overflight.gif)

**Nav2 RViz：点云、代价地图、动态障碍预测**

![Nav2 RViz](docs/demo-2026-12-30/nav2-map.gif)

完整视频（webm，高清下载/本地播放）：[Gazebo 全景](docs/demo-2026-12-30/gazebo-gate.webm) · [FAST-LIVO2 RGB+相机](docs/demo-2026-12-30/fastlivo2-fusion.webm) · [Nav2 RViz](docs/demo-2026-12-30/nav2-rviz.webm) · [视频合集页（HTML）](docs/demo-2026-12-30/index.html)

验证数据：[validation.json](docs/demo-2026-12-30/validation.json) · [contacts.jsonl](docs/demo-2026-12-30/contacts.jsonl) · [flight.csv](docs/demo-2026-12-30/flight.csv)

### V2 release（历史）

[完整跟飞演示视频（webm）](docs/v2/office-follow.webm) · [前视相机视频（webm）](docs/v2/camera.webm) · [三视图占用原理演示（html）](docs/v2/planes.html)

![追踪机跟随目标穿过门框](docs/v2/gate.jpg)

![为移动障碍让行/后退](docs/v2/yield.jpg)

![Gazebo 场景](docs/v2/gazebo.png)

![RViz 中的点云、代价地图、预测穿越代价与预测轨迹](docs/v2/rviz.png)

截图与视频来自 V2 `release` 跑次（约 57 秒）。RViz 中橙色区域是通过激光点簇运动估计得到的移动障碍前方范围，黄色细线为预测的目标轨迹。

## V2 相对 V1 改进了什么

V1 是固定五个 Nav2 航点的巡逻：不跟踪目标机，红机用 `set_pose` 直接移动，属于运动学体；与移动障碍相遇时只能靠 2D 代价地图停下/恢复，窄处容易被箱体夹住。早期固定航点评测中出现过航点超时和毫米级净空，红机也能直接穿过行人而不受影响。

V2 的改动：

| 方面 | V1 | V2 |
| --- | --- | --- |
| 任务 | 固定航点巡逻 | 前视 RGB-D 视觉跟踪红机；丢失目标后按最后速度外推（最多约 3 s）并沿最近轨迹绕障追赶，预测失效后才回退到有限角度扫描 |
| 感知 | 固定为无目标跟踪入口 | 同步 RGB-D：YOLO 权重存在时用 YOLO，否则用紧红色分割 + 深度一致性 + 机身尺寸 + 连续帧确认；输出目标相对位置、UAST 掩膜和图像方位提示 |
| 目标机 | `set_pose` 瞬移的运动学体，碰撞无后果，起点在行人轨迹上 | 物理刚体（惯量、旋翼、`MulticopterVelocityControl`），由速度和 PD 控制器驱动；碰撞会推偏/坠落；起点移到安全悬停点并等待追踪机接近；环线按曲率限速，移动平均约 1.3 m/s |
| 跟踪与机体 | 追踪机水平速度上限约 1 m/s，俯仰/高度基本不调 | 启用 UAST 视觉跟踪与 `follow_z` 高度跟随；速度/加速度上限提高（水平控制 1.35→3.0 m/s²，机体速度增益 2.7→3.5，最大线加速度 1.5→4.0 m/s²），俯仰角随加速变化；UAST 水平速度默认上限 3.00 m/s（重捕阶段 2.2 m/s），飞行高度参考上限当前默认 4.00 m（可调；V2 release 时为 2.20 m） |
| 动态避障 | Nav2 2D costmap + RPP 碰撞停车/恢复 | 激光点云按角度扇区聚成点簇，跟踪点簇运动并估计速度；在预测会被移动物体扫过的前方 2.4 m × 1.15 m 区域增加代价，选择绕后、侧移、减速或后退；安全半径 0.42 m、buffer 0.28 m、近距离惩罚阈值 0.36 m；RViz 显示 `/office_demo/predicted_obstacles` |
| 垂直避障 | 固定飞行高度 | 上方/下方深度相机与前方深度：可临时选择越过低障碍的高度；目标离得近时限制高度以保持在视野内；低于机体的低障碍（行人头顶、桌沿）只拦下降并在近处抬升，不阻止正常越障；下降时记住最近障碍高度，悬停/重捕下降也受该高度保护；门框约束优先 |
| 姿态与门框 | 仅简单速度/偏航限制 | 根据滚转/俯仰、偏航角速度和目标在画面中的位置降低速度；门框接近改为在测得门框的切向/法向坐标中控制，预留机身边缘和门柱余量，可从夹住的门角倒出 |
| 评估 | 日志零散，无接触统计 | 接触传感器接入 Gazebo，新增 `tools/monitor_follow.py` 同步记录两架无人机、障碍物位姿、速度、姿态、净空、避障状态和真实接触；真值只用于评估 |
| 测试/文档 | 无 | 26 个纯逻辑回归测试（三维包络、低障碍高度保护、预测外推、轨迹追赶、低置信度忽略、门框/姿态/避障）；`docs/v2` 和 `docs/demo-2026-12-31` 下放演示图与验证记录 |

## 雷达、FAST-LIVO2 与 EGO-Planner

- **MID-360 风格雷达**：`office_tracker_drone` 使用 40 线、水平 360°、垂直 -7°~52°、10 Hz 的 `gpu_lidar`，量程 0.1–40 m；`cloud_adapter` 输出 `/points_fastlio`。FAST-LIVO2 的 `fastlivo2_sim.yaml` 使用对应的 `lidar_type: 2` 和 `scan_line: 40`。
- **FAST-LIVO2**：订阅 `/points_fastlio`、`/camera/image`、`/imu`（以及配置中的里程计），发布 `/aft_mapped_to_init`、`/path`、`/planning_cloud` 和 `/cloud_registered`。`/planning_cloud` 是供规划使用的几何点云；`/cloud_registered` 是 VIO 帧中投影到当前相机图像得到颜色的 RGB 点云。
- **定位接入（`livo_localization`）**：`/aft_mapped_to_init` 在 FAST-LIVO2 自己的 `camera_init` 系里、`twist` 为空且只有 10 Hz。`livo_localization` 在飞机静止于起飞垫期间（等待 IMU 初始化和重力对齐稳定 2 s）用已知起飞位姿一次性锁存 `camera_init -> odom` 固定变换，之后把每个 LIVO 位姿换算到 `/odom`，用相邻位姿差分补出机体系 twist，并以同一时间戳广播 `odom -> base_link` TF。**起飞后的漂移不会被真值纠正**；`/wheel_odom` 与 `/wheel_odom_tf`（映射到 `/ground_truth_tf`）仅用于评估。细节和实测见 [docs/LIVO_LOCALIZATION.md](docs/LIVO_LOCALIZATION.md)。
- **PCL 点云只有高度色是正常的**：主 RViz（`dynamic/dynamic-nav2.rviz`）里的 `/points_fastlio` 使用 `AxisColor: Z`，表示高度，不是相机颜色。启动脚本会额外打开 `tools/fastlivo2-fusion.rviz`，其中「彩色融合点云」显示 `/cloud_registered`，并显示 `/planning_cloud` 和前视相机。看图时注意窗口标题/显示项，不要用 Nav2 窗口判断是否用了相机。
- **EGO-Planner**：`src/ego_planner/` 来自 ZJU `ego-planner-swarm` 的 ROS 2 版本（保留 GPLv3 许可），通过 `PLANNER=ego ./run_dynamic.sh` 启用。`ego_bridge` 把 MID-360 点云转到 `odom`，把目标跟随点转成 `/move_base_simple/goal`，再把 `/position_cmd` 转成机体系速度。
- **默认模式**：`PLANNER` 默认为 `uast`。`PLANNER=ego` 默认只运行 EGO 规划与可视化，飞行仍由 UAST 控制；只有显式设置 `EGO_CONTROL=1` 才会把近距离速度控制权交给 EGO。实测 EGO 接管时目标距离更长，并出现过对行人和桌子的接触，因此该接管开关仍是实验性的，不是推荐的默认配置。EGO 进程已从关键进程列表分离，节点或 `traj_server` 退出不会中止 UAST 主仿真。

## 各环节原理

1. **目标检测与测距**（`tools/office_target_range.py`）：同步 RGB 与深度图。YOLO 权重存在时输出检测框；缺失时使用紧红色阈值（避开橙色箱子和交通锥），再做深度一致性、机身物理尺寸和相邻两帧位置确认，减少误检。随后把红色机身像素投影为 `base_link` 下的目标相对位置 `/office_demo/target_relative`，同时生成 40×24 的 UAST 目标掩膜和图像方位/置信度提示。置信度低于 `--min-confidence`（默认 0.50）的检测**完全忽略**：不发布相对位置、不进 UAST 掩膜、也不发布方位提示（`uast_image_target` 发布零向量）；窗口显示 `LOW CONFIDENCE — ignored`。
2. **目标状态估计与跟随目标**（`src/sim_robot/sim_robot/target_follower.py`）：把视觉测量转到 `odom`，用 `TargetPrediction` 估计短期速度并外推；在目标前方保持约 1.40 m 的跟随点，向 Nav2 发布 `follow_goal`，向 UAST 发布跟踪点。目标丢失后，`TargetPrediction` 按最后速度继续外推最长约 6 s；UAST 目标设为沿目标最近 6 s 轨迹绕过柱子/墙角的追赶点，并朝当前方位/假设位置转头；低置信度检测（<0.50）不参与位置、掩膜、转头或丢失判定，飞控侧用 `MIN_IMAGE_CONFIDENCE=0.50` 统一门控。预测失效后才进入限定角度扫描和小范围搜索。
3. **UAST 策略**（`src/sim_robot/sim_robot/uast_policy.py` + `flight_velocity.py`）：使用 `tools/office-uast.onnx`。输入为 160×96 深度、40×24 掩膜和归一化后的速度/加速度/相对目标状态，网络输出 15 组末端位置、速度和加速度并打分；节点把候选轨迹经五次多项式展开成速度候选，再用前视深度净空、门框和目标状态筛选，选出最终速度。
4. **局部移动障碍避让**（`proximity.py`、`motion_cost.py`）：雷达点云投影成 180 个 2° 扇区并保留最近点，按角度聚类为 0.14–0.88 m 宽的紧凑表面；用 0.05–0.56 s 的历史匹配点簇中心估计移动速度。对前方 2.4 m 内、预测会被物体扫过的区域加非对称代价，并从 16 个方向、快速绕行和逃逸候选中选速度；移动障碍进入 2.4 m 范围时，如果 UAST 已明显减速，护栏会按目标距离恢复巡航速度。当前安全半径 0.42 m、额外 buffer 0.28 m、近距离惩罚阈值 0.36 m，硬碰撞筛选保留。状态机输出 `SLOW / SIDESTEP / YIELD_SLOW / YIELD_SIDESTEP / YIELD_RETREAT / BRAKE / RETREAT` 等提示。三维低速包络：前向深度按机体系扫掠盒停下水平运动；低于机体 0.6 m 内的低障碍只在近处触发抬升、并阻止下降，不阻止越障。
5. **垂直避障与目标可见性**（`vertical_avoidance.py`、上方深度相机）：前方深度中先找到满足高度的低障碍顶面，再选一个临时越障高度；越障高度由 `max_flight_height`（当前默认 4.00 m）约束。同时计算目标在当前水平距离下在画面中的上边界，限制机体高度避免目标出画。下降阶段用最近前方深度命中建立地板记忆，填补前后相机盲区；当机体已高于障碍顶面约 0.12 m 以上时，该记忆会阻止继续下降到顶面（不再只在接近越障高度时生效），门洞内下降仍由门控逻辑处理；前方低障碍在近处时优先抬升，并暂时压过视野限高和重捕下降。上下方深度、门框和高度上限共同约束垂直速度。
6. **姿态、速度与门框**（`attitude.py`、`gate_approach.py`）：根据滚转/俯仰角、偏航角速度和目标出画程度限速；门框先用连续两帧一致的门框观测确认；**低门强制过门对齐默认关闭**（`gate_passage=false`），门框由通用三维包络 + 测得门框上梁的安全带 + 垂直守卫处理，不再让追踪机停在门前等待下降/对齐。旧的 1.60 m 全局越障上限已移除。
7. **红色目标机**（`tools/move_office_target.cc`、`tools/office-target-drone.sdf`）：目标机是带惯量、四个旋翼和 `MulticopterVelocityControl` 的物理体；驱动器读取实际位姿，按脚本航线的位置/速度做速度和 PD 闭环，发布 `/office_moving_target/cmd_vel`。碰撞通过 Gazebo 物理引擎生效；机身和脚架装有接触传感器。
8. **Nav2 的角色**（`run_dynamic.sh`、`dynamic/dynamic_follow_bt.xml`）：只用 Nav2 的规划/恢复行为提供目标点更新和走廊绕行参考；`controller_server` 的 `cmd_vel` 重映射到 `/office_demo/nav_cmd_vel`，由 `target_follower` 转发到最终飞行控制。真正的跟飞速度由 UAST 与安全控制层决定。
9. **评估**（`tools/monitor_follow.py`）：订阅同一物理快照的 `dynamic_pose/info`、两架无人机的接触传感器、`ground_truth`、目标真值和视觉测量；写入 `flight.csv`、`contacts.jsonl`、`summary.json`。净空是包围球保守估计，负值不等于真实接触；接触以物理接触传感器为准。真值只用于评估，不进入控制。`tools/validate_dynamic_margins.py` 固定相位/障碍速度/目标速度批量跑矩阵，`tools/summarize_margin_runs.py` 汇总接触、净空、跟踪率（全部/目标起步后）与移动目标速度。
10. **FAST-LIVO2 与彩色点云**：FAST-LIVO2 在 LIVO 模式下用 VIO 帧的当前图像给点云投影上色；LIO 帧没有 RGB 信息。`publish_frame_world` 只在 VIO 帧生成非空彩色云时发布，避免 LIO 帧的空点云以 10 Hz 清空 RViz 中的颜色。FAST-LIVO2 的里程计经 `livo_localization` 转成 `/odom` 后供飞控、目标跟踪、Nav2 和 EGO 桥接使用；Gazebo 真值已经不参与任何控制。
11. **EGO-Planner 可选模式**（`PLANNER=ego`）：EGO 订阅 MID-360 点云、里程计和目标点，持续生成三维 B 样条轨迹；默认只供观察，UAST 继续控制飞行。设置 `EGO_CONTROL=1` 后，近距离且 EGO 有可用轨迹时由 EGO 接管三维局部速度，UAST 保留远距追赶和丢失目标后的搜索/重捕获。门框、深度净空和动态避障保护层继续生效。该接管模式尚未通过安全验收。

## 验证结果

V2 `release` 跑次（57.2 s，1021 个同步样本，1179 条视觉测量）：

- 追踪机与目标水平距离：最小 1.76 m，平均 3.43 m，最大 6.25 m（这是视觉跟随过程的实际记录，不是终端锁定距离）。
- 追踪机高度 0.26–2.17 m，目标机高度 0.50–1.37 m；高度跟随和越障策略在工作。
- 追踪机对五个移动障碍的保守净空最小值分别为：`dyn_box_west` 0.413 m、`dyn_ped_west` 0.189 m、`dyn_box_doorway` 0.465 m、`dyn_ped_east` 0.186 m、`dyn_box_east` 0.440 m。
- 实际接触：仅追踪机脚架在起飞时接触地面 1 次；没有追踪机与动态障碍或目标机的接触记录。
- 避障状态采样中触发过 `YIELD_SLOW`、`YIELD_SIDESTEP`、`YIELD_RETREAT`、`SIDESTEP`、`SLOW`、`BRAKE`、`RETREAT` 等，共记录 15 个预测代价改变控制的区段。

更长的 181 s 跑次中追踪机出现过对行人的负保守净空（最低 -0.47 m，但真实接触计数为 0），目标机因为仍是脚本飞行，撞到移动箱/行人共 5 次；说明当前版本不能承诺全程无接触。完整跑次／跟飞记录见 `outputs/V2/`（仓库外），本仓库 `docs/v2/` 保留了 release 的截图、视频和说明页。

原始摘要：`docs/v2/validation-release.json`。

### 2026-12-30 高度上限与三维门框安全跑次

- 60 s 跑次（70 s wall，默认高度上限 4.00 m）：第一门不再触发强制下降，无人机从门上方约 2.5 m 越过；这一轮只有追踪机起飞脚架接地，没有动态障碍接触，也没有门框上梁碰撞。
- 跟踪距离平均 2.52 m（速度优化轮 2.71 m）；门上方越障后目标短暂位于前视相机下方，出现 189/1280 个 `REACQUIRING` 采样，随后重新捕获目标。
- 更早一版使用 1.60 m 全局越障上限时第一门 3.70 s 通过，但该上限会阻止对高障碍的越障，而且仍在门框附近出现上梁接触；现在改为 4.00 m 高度上限 + 测得门框上梁的安全带约束。高度、速度和目标可见性之间仍需更多跑次验证。

## 快速启动

在配置 ROS 2 Humble 软件源的系统中安装依赖。

```bash
sudo apt install build-essential pkg-config python3-colcon-common-extensions python3-numpy python3-opencv python3-pyqt5 \
  ros-humble-ros-base ros-humble-ros-gz ros-humble-ros-gz-interfaces ros-humble-rviz2 \
  ros-humble-tf2-geometry-msgs ros-humble-sensor-msgs-py ros-humble-navigation2 \
  ros-humble-nav2-bringup ros-humble-nav2-regulated-pure-pursuit-controller \
  ros-humble-pcl-ros ros-humble-pcl-conversions ros-humble-cv-bridge ros-humble-image-transport \
  libpcl-dev libeigen3-dev libopencv-dev \
  libignition-transport11-dev libignition-msgs8-dev libignition-math6-dev
```

准备 UAST 模型和运行时（UAST 上游公开了训练权重；`office-uast.onnx` 由仓库脚本导出，SHA-256 与 `MODELS.sha256` 一致）：

```bash
python3 -m pip install --target deps/uast_runtime numpy==1.26.4 onnxruntime==1.18.1
git clone https://github.com/qinliangql/UAST.git vendor/UAST
git -C vendor/UAST checkout --detach 1fcf5e0d34fc2cb2a0b7cf66d83374f39adb61bf
python3 -m pip install --target deps/uast_export --index-url https://download.pytorch.org/whl/cpu torch==2.4.1+cpu
python3 -m pip install --upgrade --target deps/uast_export numpy==1.24.4 scipy==1.10.1 onnx==1.16.2 ruamel.yaml==0.18.6 onnxruntime==1.18.1
PYTHONPATH="$PWD/deps/uast_export" CUDA_VISIBLE_DEVICES='' python3 tools/export_office_uast.py
grep 'office-uast.onnx' MODELS.sha256 | sha256sum -c -
```

`tools/office-drone-yolo.onnx` 是上游没有随仓库发布的专用检测权重；有该文件时优先使用 YOLO，没有时自动回退到上面的红色 RGB-D 检测。`tools/office-uast.onnx` 按原项目约定由外部恢复，仓库的 `.gitignore` 会忽略模型文件。

```bash
./build_dynamic.sh
./run_dynamic.sh --check
./run_dynamic.sh
```

默认使用 ROS 域 73，仅本机通信。需要可用的图形桌面和 OGRE2 渲染。按 Ctrl+C 结束。

- `DYNAMIC_MODE=block ./run_dynamic.sh` 让障碍物停在航线附近。
- `DYNAMIC_SPEED_SCALE=1.0 ./run_dynamic.sh` 调整障碍物往返速度，默认 0.85。
- `UAST_MAX_SPEED=3.00 MAX_FLIGHT_HEIGHT=4.00 ./run_dynamic.sh` 指定跟飞水平速度与高度的参考上限，单位分别为米每秒和米。UAST 速度参数范围为 0.8 到 3.5，高度为 0.85 到 5.0（当前默认 4.00 m）。实际飞行受惯性、门框和传感器影响。
- `TARGET_SPEED=1.10 ./run_dynamic.sh` 调整目标环线 pace（0.5–2.5）；`TARGET_SPEED=1.10` 时目标移动平均约 1.33–1.35 m/s。`SHOW_DETECTION=0` 可关闭 YOLO 检测窗口（默认 1 显示）。
- `PLANNER=ego ./run_dynamic.sh` 启动 EGO-Planner 三维规划（默认只观察，飞控仍为 UAST）；`PLANNER=ego EGO_CONTROL=1 ./run_dynamic.sh` 启用实验性的近距离 EGO 速度接管。`FASTLIVO_RVIZ=0` 可以只保留 Nav2 窗口、不打开 FAST-LIVO2 彩色融合窗口。
- `source install/local_setup.bash && python3 -B -m unittest discover -s src/sim_robot/test` 在加载 ROS 2 环境后运行回归测试。

### 查看日志

每次启动会显示本轮 `log/patrol-*` 路径。先检查 `contact_bridge.log` 和 `monitor.log`，若桥接失败或姿态样本为空，不能把零计数解释为无碰撞。

- `flight.csv` 记录同步模型快照、水平跟踪距离、搜索状态、避障状态及最近里程计速度和欧拉角。速度和角速度来自独立话题，参考 `odom_s` 核对时差。
- `summary.json` 中的 `yield_intervals` 是预测代价改变控制选择的连续区段数。净空用无人机包围球保守估计，负值不能直接判定接触。
- `contacts.jsonl` 按两架无人机各自的机身和脚架接触传感器记录，按对方模型分组，间隔超过 0.25 秒重新计数。起飞脚架接地也会记录。红机仍按脚本飞行，没有接入追踪机的避障控制。
- `drone_follower.log`、`drone_sim.log` 和 `drone_target_range.log` 分别记录跟飞状态、飞行控制与检测后端。真值话题只用于评估。

## 需要改进的地方

- **红色目标机仍按脚本飞行**，不会主动避开移动箱和行人；当前靠平滑环线、曲率限速和足够离墙/柱/门的余量避免碰撞。换场景或改障碍相位后仍需重新核对目标机接触；目标机起步等待时间（约 9 s）偏长，是为了让追踪机先起飞接近；悬停点因前馈偏置停在环线起点后约 0.65 m，改到起点会擦 `wall_alcove`（`loop_pilot12`），暂未根治。
- **默认动态避障是局部水平和垂直决策**，EGO 混合模式仍在校验中。最终代码尚未重跑完整 12 轮多相位/多速度矩阵（本轮只有 phase 0.5 / 障碍 0.85 的两轮代表跑次）；历史长跑中仍有负保守净空或真实接触，不能承诺任意场景零接触。
- **检测回退不是学习模型**：缺少红色专用 YOLO 权重时，红色物体、遮挡和远处小目标可能导致漏检/误检；需要恢复或训练检测权重，并评估不同光照、视角和遮挡。
- **UAST 模型文件较大且未纳入仓库**（`.gitignore` 忽略 `.onnx`），新环境要按上面的导出来恢复；检测权重则需要单独准备。建议在 Release 中提供带校验值的模型文件。
- **FAST-LIVO2 已接管控制定位，但还没重跑完整验收矩阵**：`/odom` 现在来自 FAST-LIVO2（`livo_localization` 对齐 + 差分 twist），`/wheel_odom` 只做评估。已知代价：10 Hz 位姿/延迟（短测中目标跟踪频繁在 TRACKING/REACQUIRING 间切换）、启动等待 LIVO 对齐约 5–8 s（期间飞控不输出，脚架在起飞垫上有短暂地面接触）、z 向噪声在瞬态可达约 0.1 m。悬停短测与 84 s 动态短跑结果见 [docs/LIVO_LOCALIZATION.md](docs/LIVO_LOCALIZATION.md)；仍需在多相位/多速度矩阵上对比原真值基线后，才能说跟踪与避障指标不回退。实飞前还要替换仿真动力学假设。
- **EGO-Planner 仍是可选实验模式**：默认入口保持原有的 UAST 控制器；`EGO_CONTROL=1` 的近距离接管实验中出现过对行人和桌子的接触，并且跟踪距离比 UAST 长。还需要更多静态障碍、动态穿越与丢失目标跑次，先解决 EGO 对移动障碍的预测和接管边界，再考虑设为默认。
- **严格 50% 置信度过滤降低远距离跟踪率**：目标在 4.6 m 左右时 YOLO 置信度经常低于 0.50；完全忽略后跟踪率从 0.899 降到 0.622/0.626，初始锁定推迟到 5.8–8.4 s，并出现 5–7 s 长丢失。这是按用户要求执行的直接代价；需要云台、更强的检测模型，或经确认后允许低置信度只用于把镜头转过去。
- **云台相机尚未加入**：固定前视相机只有约 ±40° 水平视场，北高门上方越障时目标在下方出画；最终两轮出现 5–7 s 长丢失。下一步在独立分支 `feature/gimbal` 上评估检测云台（只给检测相机加云台并回传角度做外参变换，安全深度/门框/FAST-LIVO2 保持固定前视相机视角）。
- **动态余量仍有接近阈值的轮次**：当前安全半径 0.42 m、额外 buffer 0.28 m、近距离惩罚阈值 0.36 m、前视 2.4 m × 1.15 m；最终两轮追踪机动态净空最小 0.50/0.59 m，`loop_pilot12` 中间实验曾到 0.06 m；改障碍速度或场景后应重跑验收。
- **门框/目标遮挡、侧向快速障碍和狭小空间**仍是难点；当前碰撞只在少数长跑/极端相位出现，建议继续补充随机起始相位、`DYNAMIC_MODE=block` 和自动回归。
- **接触后处理**：目标机被撞后的落地/中止/重捕策略还不完整，接触事件与“起飞脚架接地”等正常接触也需要在评估中分开说明。

## 来源与范围

基于 [UAST-DroneAutoNav-ROS2 的 b3919be](https://github.com/hquanran-stack/UAST-DroneAutoNav-ROS2/tree/b3919be8aafff4cba55d98effc39692881410332) 本地工作副本独立整理。保留各组件原有许可和作者信息。原双机演示、[原工程说明](README-UAST.md) 和 [历史验证记录](VALIDATION.md) 只对应原跟踪项目。原入口 `./run.sh office` 仍需另行恢复权重，默认加载原 Office 场景。
