# 2026-12-31 技术记录：低空平滑环线、混合门、通用三维守卫与目标重捕

本轮在分支 `review/yolo-ego` 上完成，验证后合并到本机 `main` 并推送到 [hquanran-stack/Drone-Dynamic-Avoidance-ROS2](https://github.com/hquanran-stack/Drone-Dynamic-Avoidance-ROS2)。运行环境：ROS 2 Humble + Gazebo Fortress，`DYNAMIC_MODE=patrol`，`UAST_MAX_SPEED=3.00`，`MAX_FLIGHT_HEIGHT=4.00`，`TARGET_SPEED=1.10`。完整逐轮数据在仓库外 `outputs/margin-validation/`，本目录保留了代表跑次的数据和对比文件。

## 演示（`demo_final`，phase 0.5 / 障碍速度 0.85）

![目标环线与追踪机](demo-2026-12-31/gazebo.jpg)

**目标起步与西侧环线（Gazebo 全景）**

![follow-start](demo-2026-12-31/follow-start.gif)

**中央门洞、南弧与圆环门附近**

![follow-gate](demo-2026-12-31/follow-gate.gif)

**东侧绕柱与北侧返程**

![follow-end](demo-2026-12-31/follow-end.gif)

**YOLO 检测窗口（置信度、距离与目标相对位置）**

![detection](demo-2026-12-31/detection.gif)

> 以上素材来自最终代码的同一次跑次 `demo_final`（`runs/p0.5_s0.85_r1`）。这次跑次本身也暴露了本轮未解决的问题：严格 50% 置信度过滤后初始锁定慢、并出现两段 5–7 s 的长丢失；GIF 里 `REACQUIRING` 与 `NO FIX` 片段是真实状态，不是剪辑。数据见 [demo_final flight.csv](demo-2026-12-31/flight.csv) / [summary.json](demo-2026-12-31/summary.json) / [comparison](demo-2026-12-31/validation-comparison.md)。

## 结果摘要

- **目标机**：闭合低空环线（0.45 m 采样、1.60 m 高），直道约 1.45 m/s、急弯约 0.93 m/s；默认 pace 1.10 时移动平均 **1.33–1.35 m/s**。目标机无避障，靠航线本身避墙/柱/门/行人。最终两轮（`loop_pilot13`、`demo_final`）目标机**零接触**，含起飞；此前版本在起飞阶段偶发 `target/ground` 接触（`loop_pilot10`、`p1_s0.6_r1`），已通过“先启动控制器再生成目标机 + 生成高度 2.0 m”修正。
- **追踪机**：通用三维包络拦截门楣/门沿/行人；低障碍只拦下降；关闭会把追踪机卡在门前的低门强制对齐（`gate_passage=false`）。目标丢失后按最后速度外推最长 6 s，并沿目标最近 6 s 轨迹绕障追赶。
- **置信度（按用户要求）**：YOLO 置信度 **低于 0.50 完全忽略**——不发布 `target_relative`、不进 UAST 掩膜、不发布方位提示，飞控也不拿它转头或判定丢失。`--min-confidence` 默认 0.50，飞控侧 `MIN_IMAGE_CONFIDENCE = 0.50`。
- **代表跑次**（同一 phase 0.5 / 障碍 0.85 / 目标 1.10）：`loop_pilot13` 跟踪率 **0.622**、平均距离 4.01 m、追踪机动态净空最小 0.50 m、目标动态净空 0.30 m；`demo_final` 跟踪率 **0.626**、平均距离 4.14 m、动态净空最小 0.59 m、目标净空 0.30 m。两轮真实接触都只有追踪机起飞脚架接地 1 次；无目标接触、无动态/门框接触。
- **对比 `loop_pilot11`**（同一 phase/speed，但当时低置信度方位仍用于把镜头转向目标，且目标生成高度 1.60 m）：跟踪率 **0.899**、平均距离 3.69 m、动态净空最小 0.23 m。严格 50% 过滤把跟踪率拉低约 0.27，这是本轮最明确的未解决代价。

## 难点与处理

### 1. 目标机为什么定在 1.3 m/s，而不是 2 m/s

目标机是真实四旋翼物理体：`MulticopterVelocityControl`，最大线加速度 **1.5 m/s²**。跟踪时间参数化参考点时，转角稳态误差近似满足 `e ≈ a·τ/k`，其中 `a = v²/R` 是向心加速度。这个办公室里柱子/门之间的可用转弯半径大约 1.1–1.4 m：

| 目标速度 | R=1.1 m 所需向心加速度 | 相对 1.5 m/s² 上限 |
|---:|---:|---|
| 2.0 m/s | 3.64 m/s² | 超限 2.4 倍，必切弯 |
| 1.5 m/s | 2.05 m/s² | 超限 |
| 1.35 m/s | 1.66 m/s² | 略超；弯道降到 0.93 m/s 时 0.79 m/s² |
| 0.93 m/s | 0.79 m/s² | 有足够余量 |

实测 2 m/s 的几轮（`target2_pilot*`、`highgate_pilot*`）目标机持续撞门环、annex 隔墙、柱子、桌子，目标速度掉到 1.04 m/s，追踪率 0.26–0.46；1.4 m/s 也会在 pillar_east、东门环、annex 门柱处碰撞。把目标横向/转向增益从 1.2 拉到 3.0–5.0 反而更差（速度均值 1.04、跟踪 0.42）。因此做成 1.2–1.5 m/s，并用“直道快、弯道慢”的曲率调度解决转弯超调。

### 2. 目标机没有避障，航线必须自己无碰撞

目标是脚本飞行，不会避墙/柱/门/动态障碍，所以预设航线就是它的全部安全边界。走过的坑：

- **闭合环首尾停顿**：旧的 `route_position` 在起点/终点把切向设为 0，目标每到起点先停再走；换向时冲出去撞墙。改为闭环切向连续（`rate_at` 用首尾相邻段做调和平均），不再在起点停。
- **恒速 vs 曲率限速**：只把采样点加密到 0.45 m、恒速 1.35 m/s 时，目标在 pillar_west 北侧 U 弯冲宽约 1 m，撞 `wall_north`、`wall_mid_north`；改成按曲率限速（直道 1.45、最紧弯 0.93）后轨迹落在环线 0.3 m 内。
- **尝试把悬停点改到环线起点**（`loop_pilot12`）：同时把悬停前馈置零后，目标在第一次 practice 弯切宽，`12.18 s` 擦到 `wall_alcove`。因此保留已验证的悬停偏移（`(-2.84,-0.25)` 附近）和前馈逻辑；生成点仍为 `(-2.40,-1.20)`，只把生成高度抬到 2.0 m。
- **起飞掉地**：目标控制器原先在 `ros_gz_sim create` 之后才启动，目标会先自由落体 0.5 s 左右，`loop_pilot10` 和 `p1_s0.6_r1` 出现过 `target/ground` 接触。现在先启动 `move_office_target`，再 `create`；目标生成在 2.0 m，旋翼起转期间短暂下沉（最终两轮最低 1.36 m / 1.00 m），随后稳定在 1.60 m 悬停等待约 9 s，不再接触地面。
- 最终环线 80 个路点、总长约 35 m，最小转弯半径约 1.1 m；**目标除悬停等待外的移动平均 1.33–1.35 m/s**。最终两轮 `contacts.jsonl` 中没有目标机接触。

### 3. 门：高低混合、圆形、在航线上

第一版只有 2.0 m 同高方门；按反馈改成：

| 门 | 模型 | 位置 | 开口 | 是否在航线 |
|---|---|---|---|---|
| `doorway` | 低方门 `office_fpv_gate` | (0.98, -0.12) | 0.16–1.88 m | 是（目标穿过两次） |
| `practice` | 低方门（转 90°） | (-3.42, 2.00) | 0.16–1.88 m | 是 |
| `north` | 高方门 `office_fpv_gate_tall` | (5.20, 3.65) | 1.12–2.80 m | 是 |
| `east` | 圆环门 `office_fpv_gate_round` | (3.95, -3.18) | 内半径 1.15 m，0.70–3.00 m | 是 |
| `annex_entry` | 高方门 | (8.72, 1.43) | 1.12–2.80 m | 否（annex 扩展线） |
| `annex_workshop` | 圆环门 | (12.15, 2.28) | 0.70–3.00 m | 否（annex 扩展线） |

关键点：

- “架高”被明确为**整个门洞抬高**（下梁也离地），而不是只加高上梁。`office_fpv_gate_tall` 的下梁抬到 1.06 m；圆环门是 48×12 段的圆环网格。
- **不是只给门服务**：门框上梁/门柱/墙/桌子都由通用三维包络处理；门识别只保留过门对齐代码且默认关闭（`gate_passage=false`），避免卡门。
- 新增模型必须同时加进 `setup.py` 的 `tree(...)`。第一次漏加导致运行时找不到 `office_fpv_gate_tall`，场景里门直接消失；已修复并用 spawn 日志核对 6 扇门全部 `OK creation`。
- 圆环门在航线南弧上，目标过门时圆心偏移约 0.1 m；横向误差 0.5 m 内仍在内半径 1.15 m 的环内。

### 4. 追踪机为什么不再靠门识别，以及通用三维守卫

旧方案的问题：2D 水平雷达带只看机体高度附近；前向深度检查只在一个制动距离平面取样；门楣/门柱上梁、桌沿、行人头顶等三维障碍会漏。

最终改成：

- `GateClearance.corridor_obstacle(ahead, target_body)`：取前向深度中所有点，换到机体系，检查是否落入扫掠机体盒（宽 ±0.34 m、上下按机体包络、前向到制动距离）。目标机单独排除。检测到非目标障碍就**先停水平**，再由垂直层决定升降；不依赖任何门识别。
- **低障碍只拦下降**：低于机体 0.6 m 内的点（行人头顶 1.7 m、桌沿 0.75 m 等）不阻止飞越，但当机体下降或前方 1.2 m 内有低点时抬升，并暂时压过视野限高和重捕下降。
- **地板记忆阈值**：`approach_floor` 改为“机体已高于障碍顶面约 0.12 m 以上就阻止继续下降”，同时门洞内（低于顶面）仍允许下降；门控逻辑优先。
- **关闭低门强制对齐**：`gate_passage` 默认 `false`。`loop_pilot10` 中追踪机在 practice 门前 `ALIGN` 后卡了约 8 s（`HOLD: waiting for descent clearance before gate` / 3D hold / `measured gate expired`），目标已飞远；`loop_pilot11` 关闭后不再出现 `ALIGN`，全程只靠通用守卫和上梁安全带通过门框，动态/门框接触为零。

### 5. 动态障碍余量与行人盲区

- 余量从 `RADIUS=0.38, BUFFER=0.20, close=0.28, LOOKAHEAD=1.8, WIDTH=1.0, front_cost 4.2/0.65` 调到 `0.42 / 0.28 / 0.36 / 2.4 / 1.15 / 5.2/0.85`。最终两轮追踪机动态净空最小 **0.50 m（pilot13）/ 0.59 m（demo_final）**，均无动态/门框接触；`loop_pilot3` 曾在 24.5 s 擦到 `dyn_ped_east`（追踪机 1.86 m 高、行人 1.7 m 高，2D 雷达带和下降相机都在盲区），之后用低障碍下降保护 + 更大余量消除。
- 目标机对动态障碍的净空由航线决定：`box_doorway` 0.33–0.34、`ped_east` 0.30–0.32、`box_east` 0.50–0.53 m，均未接触。
- 注意：监控的“保守净空”把目标半径 0.25 m、高度 0.475 m 等按包围球估算，负值不等于真实接触；最终以 `contacts.jsonl` 的物理接触为准。`loop_pilot12`（中间实验）出现过 `tracker/dyn_ped_east` 0.06 m 的低净空和 `target/wall_alcove` 接触，虽然最终配置已避免，但说明局部避障余量并非对任意相位都宽裕。

### 6. 目标丢失与重捕

`loop_pilot2`（改前）跟踪率 0.693，丢失 9 次、最长 7.1 s；原因不是目标机碰撞，而是：

- 目标绕过 pillar_west 或中央隔墙时被遮挡，追踪机切内圈到柱子另一侧；
- 丢锁后旧策略先停在原地/小范围扫描，目标以 1.3 m/s 继续走，越丢越远；
- 固定前视相机只有 ±40°，追踪机偏航没跟上目标方位时目标出画。

本轮的处理：

1. **预测**：`TargetPrediction.estimate` 在丢失时允许最长 6 s 的外推（最后观测 + 最后速度）；`publish_virtual_target` 在 RViz 显示假设目标位置。
2. **沿轨迹追**：`trail_chase_goal` 取目标最近 6 s 轨迹上距当前最近点前方约 1.2 m 的点，并把外推位置接在轨迹末端；绕柱子/墙角时走目标走过的可通行一侧，不直穿障碍。
3. **严格置信度**：`office_target_range.py` 对低于 0.50 的框不发布位置、掩膜和方位（`uast_image_target` 发布零向量，等同“本帧无目标”）；`target_follower.py` 的 `MIN_IMAGE_CONFIDENCE=0.50` 统一门控 `observe_image_target`、`live_image_bearing` 和跟踪时的图像方位覆盖。这样低置信度误检不会让镜头或无人机被带偏。
4. **重捕速度**：`REACQUIRING` 阶段最大水平速度 2.2 m/s；相机朝向由目标/外推/轨迹方位控制。
5. **结果与代价**：`loop_pilot8`（旧置信度逻辑）0.954、`loop_pilot11` 0.899；改成严格 50% 后，`loop_pilot13` 0.622、`demo_final` 0.626。初始锁定从 3.6–3.8 s 推迟到 5.8–8.4 s，并出现 5–7 s 长丢失（一段在 16–23 s，一段在北高门 33.5–41.1 s）。这是按“50% 以下不管”执行的直接代价，详见“未解决问题”。

### 7. 失败/被否定的尝试

| 尝试 | 现象 | 结论 |
|---|---|---|
| 目标 2.0 / 1.4 m/s 保持原航线 | 目标撞门环/门柱/annex 隔墙/pillar/桌子、坠落；追踪率 0.26–0.46 | 加速度上限 + 急弯不可行；改 1.2–1.5 m/s + 曲率限速 |
| 把目标增益从 1.2 提到 3.0–5.0 | 目标均速反而 1.04、跟踪 0.42，切弯更大 | 退回 2.0；靠航线和限速 |
| 只加高门上梁、下梁留在地面 | 被否定：“下梁还在地上，架高了不等于更容易” | 改为整个门洞抬高（下梁 1.06 m） |
| 把圆环/高门放在非航线上 | 用户要求“最好航线上” | 东圆环移到南弧、北高门放到北返航线 |
| 新门模型只落盘不加 `setup.py` | 运行时找不到门，场景门消失 | 补 `tree('models/office_fpv_gate_tall')` 并核对 spawn |
| 低障碍包络直接扩到 -0.6 m | 追踪机在 2.8 m 飞越门/墙顶时被 3D hold 停住（`loop_pilot4` 跟踪 0.582） | 改为“低于机体 0.6 m 只拦下降/近处抬升”，不拦正常越障 |
| 给目标低门做强制 `ALIGN` 过门 | `loop_pilot10` 追踪机卡在 practice 门前约 8 s，目标飞远 | `gate_passage=false`，通用三维守卫 + 上梁安全带替代 |
| 低置信度方位仍用于转头（`loop_pilot11`） | 跟踪 0.899，但用户要求 50% 以下不管 | 改为严格忽略；跟踪降到 0.62–0.63（未解决代价） |
| 目标生成在 2.0 m 但控制器仍后启动 | `loop_pilot10`、`p1_s0.6_r1` 起飞阶段 `target/ground` 接触 | 先启动控制器再生成；目标生成高度 2.0 m |
| 目标悬停点改到环线起点并去掉悬停前馈（`loop_pilot12`） | 第一次 practice 弯切宽，`12.18 s` 撞 `wall_alcove`；追踪机动态净空 0.06 m | 回退悬停偏移和前馈逻辑；仅保留先启动控制器和生成高度 2.0 m |
| 目标航点少/急弯/闭合点停顿 | 目标撞墙、撞柱 | 0.45 m 采样 + 闭环切向 + 曲率限速 |

## 技术细节

### 目标机（`tools/move_office_target.cc`）

- `flight_route`：80 个路点（79 个 0.45 m 采样 + 首尾重复的闭合点），`flight_time_scale=1.65`，默认 `pace=1.10`，参考速度 = 路点弧长 / 时间片；时间片按 `v_ref = min(1.45, sqrt(0.75 / κ))` 生成。
- 位置反馈：水平 2.0、垂直 1.5（限幅 ±1.3 m/s）、偏航 2.2（限幅 ±3 rad/s）；水平速度限幅 2.6 m/s。闭环切向用相邻段斜率调和平均；`target_at` 在 `fmod` 环线时间上插值。
- `run_dynamic.sh` 在 `sleep 4` 后**先启动** `move_office_target`，再 `ros_gz_sim create -x -2.40 -y -1.20 -z 2.00`；`office_jetson.launch.py` 同样先启动控制器、drone 目标生成高度改为 2.00。目标悬停等待约 9 s 后起步。
- 遥控/着陆逻辑保留；`clear_of_gate` 使用新的 6 门/通道坐标。

### 追踪机控制（`flight_velocity.py`、`target_follower.py`、`proximity.py`、`motion_cost.py`、`gate_clearance.py`、`vertical_avoidance.py`）

- 目标跟踪：UAST ONNX 输出候选轨迹；目标丢失时 `TargetPrediction` 外推（最长 6 s）+ `trail_chase_goal`；`MIN_IMAGE_CONFIDENCE=0.50`；以上方位/位置均只在置信度 ≥0.50 时采用；重捕上限 2.2 m/s。
- 三维守卫：`ahead = max(0.72, 0.43 + 0.30*speed + speed²/(2*1.25)) + 0.20`；`HALF_WIDTH=0.34`, `BELOW_BODY=0.145`, `ABOVE_BODY=0.215`；低障碍 `below_margin=0.45`；`low[0] < 1.2` 时抬升 0.35 m/s 并屏蔽 `view_limit`/`recovery_descent`。
- `approach_floor`：`position.z >= height - 0.34`（障碍顶面 + 约 0.12 m 机体余量）时作为地板；否则（门洞内）不抬。
- 动态避障：`RADIUS=0.42, BUFFER=0.28, close=0.36, LOOKAHEAD=2.4, WIDTH=1.15, front_cost=5.2/0.85`；`movers` 速度 0.14–0.78 m/s。
- 门：`gate_observation` 上梁安全带保留；`uast_gate`/`passage` 仅在 `gate_passage:=true` 时启用（默认 false）。
- 感知：`office_target_range.py` 默认 YOLO v3（`office-drone-v3.onnx`），`--min-confidence` 默认 0.50；低于阈值时位置/掩膜/方位全部忽略，窗口显示 `LOW CONFIDENCE — ignored`；检测云台计划在独立分支 `feature/gimbal` 中加入（尚未实现）。

### 验证工具

- `tools/validate_dynamic_margins.py`：固定 `DYNAMIC_PHASE`、`DYNAMIC_SPEED_SCALE`、`TARGET_SPEED`、固定仿真时长，自动归档。
- `tools/summarize_margin_runs.py`：逐轮/聚合接触、保守净空、跟踪率（全部/目标起步后）、范围、速度、目标移动速度（全部/移动）、低余量样本；输出 `comparison.md/json`。
- `tools/monitor_follow.py`：物理接触、同步位姿、动态障碍净空（包围球保守估计）。

## 对比与未解决问题

### 对比（baseline 为旧版本 12 轮；其余为同一 phase 0.5 / 障碍速度 0.85 / 目标 1.10 的代表跑次）

| 指标 | baseline（旧版 12 轮） | loop_pilot11（低置信度方位仍转头） | loop_pilot13（最终代码） | demo_final（最终代码，GIF 跑次） |
|---|---:|---:|---:|---:|
| 轮数 | 12 | 1 | 1 | 1 |
| 追踪机无动态/门框接触轮数 | 7/12 | 1/1 | 1/1 | 1/1 |
| 追踪机动态 / 门框接触 | 4 / 2 | 0 / 0 | 0 / 0 | 0 / 0 |
| 目标机动态接触 | 13 | 0 | 0 | 0 |
| 最差动态净空（m） | -0.12 | 0.23 | 0.50 | 0.59 |
| 最差目标净空（m） | -0.12 | 0.32 | 0.30 | 0.30 |
| 跟踪率 | 0.875 | 0.899 | 0.622 | 0.626 |
| 平均跟飞距离（m） | 2.47 | 3.69 | 4.01 | 4.14 |
| 目标移动平均速度（m/s） | 0.68 | 1.34 | 1.35 | 1.34 |
| 真实接触 | 追踪机动态/门框接触与目标动态接触见上；另有起飞脚架接地 | 仅起飞脚架 1 次 | 仅起飞脚架 1 次 | 仅起飞脚架 1 次 |

- baseline 的 12 轮来自旧代码（目标速度 0.61–0.64 m/s 的旧航线、旧门布局、旧置信度处理），用于说明本轮在**接触/门框/目标速度**上的变化，不是同代码的严格 A/B。
- `loop_pilot11` 与最终代码的唯一实质差别是低置信度方位是否参与转头，以及目标生成高度/启动顺序；它说明了严格 50% 的跟踪代价。
- 完整 12 轮多相位 × 多速度矩阵（0.0/0.5/1.0/1.5 × 0.6/0.85/1.1）**没有在最终代码上重跑**：时间原因，本轮只完成了上述代表跑次。复现命令见文末，建议合并云台分支前补跑。

### 未解决问题

1. **严格 50% 置信度与跟踪稳定性冲突**：目标在 4.6 m 左右时 YOLO 置信度经常低于 0.50；完全忽略后，初始锁定推迟到 5.8–8.4 s，并出现 5–7 s 长丢失（`loop_pilot13` 0.622、`demo_final` 0.626，对比 `loop_pilot11` 0.899）。这是按“50% 以下不管”执行的直接结果。可选方向：检测云台（保持目标在画面内/拉近距离）、提升远距离检测置信度、或经用户确认后允许低置信度只用于把镜头转过去（不参与位置/掩膜/追赶）。
2. **北高门上方越障导致目标脱离视野**：`loop_pilot13` 在 33.5–41.1 s 追踪机爬到 2.6–3.0 m 越过 2.80 m 高的 north 门，目标在 1.6 m 下方，固定前视相机看不到目标，丢失 7.6 s；`demo_final` 也有多段类似丢失。需要云台视角或“过门后主动降高看目标”的策略。
3. **完整矩阵未重跑**：最终代码只有 phase 0.5 / 障碍 0.85 的 2 轮（pilot13、demo_final），不同相位/障碍速度下的接触和跟踪率未知；`loop_pilot12` 曾出现 `tracker/dyn_ped_east` 0.06 m 与 `target/wall_alcove` 接触。
4. **目标机悬停点是一个前馈偏置点**：悬停在 `(-2.84,-0.25)` 而不是环线起点 `(-2.20,-0.30)`，启动时先横移约 0.65 m；改到环线起点会撞 `wall_alcove`（pilot12），所以暂时保留。
5. **动态余量仍有接近阈值的轮次**：目标对动态障碍净空 0.30 m（`ped_east`/`box_doorway`），追踪机在个别相位可能接近 0.06 m；改障碍速度/场景后必须重跑。
6. **EGO / FAST-LIVO2**：EGO 仍是实验模式，默认飞控为 UAST；在本轮验证里 FAST-LIVO2 仍只做可视化/建图，飞控定位为 `/wheel_odom`。（后续已把飞控/跟踪/Nav2 定位切到 FAST-LIVO2 的 `/odom`，`/wheel_odom` 仅保留评估；该改动后的复验见 `docs/LIVO_LOCALIZATION.md`。）

## 复现

```bash
./build_dynamic.sh
python3 -B -m unittest discover -s src/sim_robot/test
# 代表单轮（与 pilot13/demo_final 相同配置）：
python3 tools/validate_dynamic_margins.py --tag my_run --phases 0.5 --speeds 0.85
# 补跑完整矩阵（最终代码尚未跑完）：
python3 tools/validate_dynamic_margins.py --tag matrix_2026-12-31 --phases 0.0 0.5 1.0 1.5 --speeds 0.6 0.85 1.1
python3 tools/summarize_margin_runs.py --tags baseline loop_pilot11 loop_pilot13 demo_final
```
