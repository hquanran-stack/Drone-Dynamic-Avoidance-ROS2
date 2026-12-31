# 系统流程图

本文用 Mermaid 图说明当前版本（`main`，2026-12-31）的节点拓扑、跟踪状态机与飞控单周期决策顺序。图中参数均为默认值，可在 `run_dynamic.sh` 中用环境变量覆盖。GitHub 会直接渲染下面的图。

## 1. 系统总体数据流

```mermaid
flowchart LR
  subgraph SIM["仿真与传感器 · Gazebo Fortress"]
    GZ["indoor_office 场景<br/>追踪机 + 目标机 + 5 个动态障碍 + 6 扇门"]
    CAM["前视 RGB-D 相机<br/>/camera/image · /camera/depth_image"]
    DEEP["上方 / 下方深度相机"]
    LID["MID-360 风格 40 线激光雷达<br/>/points_fastlio"]
    ODOM["/wheel_odom<br/>（当前飞控定位源）"]
    TGT["move_office_target<br/>目标机脚本环线 1.60 m · 曲率限速"]
  end

  subgraph PER["感知"]
    DET["office_target_range.py<br/>YOLO v3 优先，缺失时红色 RGB-D 回退<br/>置信度 &lt; 0.50 完全忽略"]
  end

  subgraph EST["目标估计与导航参考"]
    FOL["target_follower<br/>TargetPrediction 外推 · 搜索 / 重捕状态机"]
    NAV["Nav2 栈 controller / planner / behaviors / bt_navigator<br/>dynamic_follow_bt.xml"]
  end

  subgraph CTL["飞控与安全护栏 · flight_velocity"]
    FLIGHTV["flight_velocity 主循环<br/>控制权仲裁 + 护栏 + 限幅"]
    UAST["UAST 策略 office-uast.onnx<br/>160×96 深度 + 40×24 掩膜 + 运动状态"]
    GATE["门框门控 gate_approach / gate_clearance<br/>上梁安全带 · 门柱余量"]
    PROX["近距动态避障 proximity / motion_cost<br/>180 扇区 · 前视 2.4 m × 1.15 m 预测代价"]
    VERT["垂直守卫 guard_height<br/>越障高度 · 低障碍只拦下降"]
    CLEAR["目标净空 keep_target_clearance<br/>姿态限速 · 加速度限幅"]
  end

  subgraph AUX["可选 / 观察 · 不接管默认飞控"]
    LIVO["FAST-LIVO2<br/>/aft_mapped_to_init · /path · /cloud_registered"]
    EGO["EGO-Planner<br/>PLANNER=ego；EGO_CONTROL=1 才近距离接管"]
  end

  subgraph EVAL["评估 · 真值只用于评估"]
    MON["monitor_follow.py + 接触传感器<br/>flight.csv · contacts.jsonl · summary.json"]
  end

  GZ --> CAM
  GZ --> DEEP
  GZ --> LID
  GZ --> ODOM
  GZ -- "/office_demo/target_truth（仅评估）" --> MON
  GZ -- "接触传感器 + dynamic_pose/info" --> MON
  TGT -. "物理体实际位姿" .-> GZ

  CAM --> DET
  DET -- "/office_demo/target_relative<br/>/office_demo/uast_mask · uast_image_target" --> FOL
  DET -- "target_relative" --> MON
  DET -- "uast_mask" --> UAST
  LID --> FOL
  LID --> PROX
  DEEP --> FLIGHTV
  ODOM --> FLIGHTV

  FOL -- "/office_demo/uast_goal · mission_state<br/>target_prediction · search_goal" --> UAST
  FOL -- "/office_demo/follow_goal" --> NAV
  NAV -- "/office_demo/nav_cmd_vel" --> FOL
  FOL -- "/cmd_vel（导航参考 / 回退）" --> FLIGHTV

  CAM --> FLIGHTV
  UAST --> FLIGHTV
  GATE --> FLIGHTV
  PROX --> FLIGHTV
  VERT --> FLIGHTV
  CLEAR --> FLIGHTV
  FLIGHTV -- "/office_tracker_drone/cmd_vel" --> GZ
  FLIGHTV -- "/office_demo/proximity · gate_status · uast_status" --> MON

  CAM --> LIVO
  LID --> LIVO
  GZ -- "/imu" --> LIVO
  LID --> EGO
  ODOM --> EGO
  FOL -- "跟随点 → /move_base_simple/goal" --> EGO
  EGO -. "/cmd_vel（仅 EGO_CONTROL=1）" .-> FLIGHTV
```

要点：

- 真正下发追踪机速度的只有 `flight_velocity`，最终话题 `/office_tracker_drone/cmd_vel`；Nav2、target_follower、EGO 都只是提供参考或候选。
- `/points_fastlio` 同时送给 FAST-LIVO2、target_follower（走廊参考）、`flight_velocity`（近距动态障碍）和可选的 EGO。
- 目标真值 `/office_demo/target_truth` 与 `dynamic_pose/info` 只进评估节点，不进入控制。

## 2. 目标跟踪状态机 · target_follower

```mermaid
stateDiagram-v2
  [*] --> SEARCHING: 尚无视觉锁定 / 预测失效

  SEARCHING --> TRACKING: 视觉测量新鲜且置信度 ≥ 0.50
  TRACKING --> REACQUIRING: 目标丢失 / 图像方位为零 / 超时 0.28–0.42 s
  REACQUIRING --> TRACKING: 重新获得新鲜视觉测量
  REACQUIRING --> SEARCHING: 外推超过约 6 s 失效
  SEARCHING --> REACQUIRING: 收到图像方位提示 / 找到最近 6 s 轨迹

  note right of TRACKING
    在目标前方约 1.40 m 生成跟随点
    发布 uast_goal / uast_mask / prediction
  end note

  note right of REACQUIRING
    按最后速度外推（≤ 6 s）
    沿最近 6 s 轨迹绕柱、绕墙追赶
    朝当前图像方位转头
  end note

  note right of SEARCHING
    转向最后方位并做限定角度扫描
    扫描失败后回到小范围搜索
  end note
```

置信度门控：`< 0.50` 的检测会被**完全忽略**——不发布 `target_relative`、不进 UAST 掩膜、不发布方位提示，也不用于判定丢失。飞控侧用 `MIN_IMAGE_CONFIDENCE=0.50` 统一门控。

## 3. 飞控单周期决策顺序 · flight_velocity.command_flight

优先级从高到低：**UAST 路径 / 门框净空 > Nav2 或 EGO 参考 > 目标净空 > 动态障碍与垂直守卫**。

```mermaid
flowchart TD
  A["每个控制周期<br/>读取位姿与各输入时间戳"] --> B{"位姿新鲜？<br/>超时 ≤ 0.4 s"}
  B -- 否 --> HOLD["输出零速度 HOLD"]
  B -- 是 --> ALT["高度通道 follow_z<br/>目标/预测 z − 0.20 m，限幅 0.48–1.12 m<br/>RETURNING / landing 改用悬停高度"]

  ALT --> D{"UAST 激活？<br/>mission_state ∈ 空 / SEARCHING / TRACKING / REACQUIRING<br/>且 !ego_engaged、高度 ≥ 0.43 m、uast_goal 新鲜"}
  D -- 是 --> E["update_gate + update_uast_gate<br/>uast_tracking：候选轨迹经五次多项式展开后筛选"]
  E --> F{"存在可行轨迹？"}
  F -- 是 --> OUT["发布 /office_tracker_drone/cmd_vel"]
  F -- "否，且持续 ≥ 0.75 s" --> GP["handoff → GATE_CLEARANCE / pass_gate"]
  GP --> OUT

  D -- 否 --> G{"导航参考可用？<br/>/cmd_vel 新鲜 ≤ 0.35 s 且高度 ≥ 0.43 m"}
  G -- 是 --> G1["采用导航速度<br/>owner = EGO_TRACK / NAV2_RETURN / NAV2"]
  G -- 否 --> HOLD2["HOLD"]
  G1 --> P
  HOLD2 --> P{"非 UAST 且 cmd.x > 0.02 或存在门目标？"}

  P -- 是 --> Q["update_gate → start_passage → pass_gate<br/>前方深度阻塞：减速或 FLIGHT_CLEARANCE_HOLD"]
  P -- 否 --> R
  Q --> R["follow_z：keep_target_clearance 目标净空<br/>导航 / 搜索受阻时 recover_blocked_search"]
  R --> S["速度限幅：前进加速度 ≤ 3.0 m/s²（制动不限）<br/>偏航角加速度 7.0 rad/s²"]
  S --> T{"proximity_guard 开启且高度 ≥ 0.43 m？"}
  T -- 否 --> OUT
  T -- 是 --> U["guard_command：动态障碍预测代价筛选<br/>安全半径 0.42 m · buffer 0.28 m · 近距惩罚 0.36 m<br/>状态 SLOW / SIDESTEP / YIELD_* / BRAKE / RETREAT<br/>guard_height：临时越障高度 + 低障碍只拦下降"]
  U --> OUT
```

补充规则：

- `SEARCHING` 且 `follow_z` 开启时，水平与垂直速度被清零，避免旧的 UAST 计划在转头扫描时继续平移（视觉定位过期即 `HOLD`）。
- 门框约束 `passage` 一旦建立，本周期直接走 `pass_gate`，不再接受 UAST 轨迹。
- 低障碍（行人头顶、桌沿等低于机体约 0.6 m 的障碍）只阻止下降并在近处抬升，不阻止正常越障；下降时用最近前方深度命中建立地板记忆。
- 目标机 `move_office_target` 是独立物理体，只按脚本环线 / PD 闭环飞行，不参与追踪机的避障控制。

## 4. 可选模式 · PLANNER=ego

```mermaid
flowchart LR
  LID["/points_fastlio"] --> EGON["EGO-Planner<br/>ego_planner.launch.py"]
  ODOM["/wheel_odom"] --> EGON
  FOL["target_follower<br/>跟随点"] -- "/move_base_simple/goal" --> BR["ego_bridge"]
  BR --> EGON
  EGON -- "/position_cmd" --> BR
  BR -- "/cmd_vel" --> FV["flight_velocity"]
  FV -- "仅 EGO_CONTROL=1 且<br/>进入 enter_range / 未超 exit_range<br/>且目标可见时 ego_engaged" --> CMD["/office_tracker_drone/cmd_vel"]
```

- 默认 `PLANNER=uast`；`PLANNER=ego` 只启动 EGO 规划与可视化，飞控仍是 UAST。
- `EGO_CONTROL=1` 才会在近距离把速度控制权交给 EGO，UAST 保留远距追赶与丢失后的搜索 / 重捕；该接管仍是实验性的，不是推荐默认配置。

## 5. 关键话题速查

| 话题 | 发布方 | 订阅方 | 用途 |
| --- | --- | --- | --- |
| `/camera/image`、`/camera/depth_image` | Gazebo 桥接 | 检测节点、`flight_velocity`、FAST-LIVO2 | 视觉检测、深度护栏、彩色融合 |
| `/office_demo/target_relative` | `office_target_range.py` | `target_follower`、`flight_velocity` | 目标相对位置 |
| `/office_demo/uast_mask`、`uast_image_target` | `office_target_range.py` | `flight_velocity`、`target_follower` | UAST 掩膜、图像方位提示 |
| `/office_demo/uast_goal`、`mission_state` | `target_follower` | `flight_velocity` | 跟踪点与阶段 |
| `/office_demo/follow_goal`、`/office_demo/nav_cmd_vel` | `target_follower` ↔ Nav2 | Nav2 / `target_follower` | 跟随点更新与走廊参考 |
| `/points_fastlio` | 雷达适配 / 仿真 | FAST-LIVO2、`flight_velocity`、EGO | 近距动态障碍与规划 |
| `/office_tracker_drone/cmd_vel` | `flight_velocity` | Gazebo 速度控制器 | 追踪机最终速度指令 |
| `/office_demo/target_truth`、`dynamic_pose/info`、接触话题 | 仿真 / 桥接 | 仅 `monitor_follow.py` | 评估，不参与控制 |
