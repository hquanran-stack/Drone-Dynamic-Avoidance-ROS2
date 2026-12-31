# 算法细节：三维守护与 UAST 局部规划

本文是 `docs/FLOWCHART.md` 的进阶补充，数值与当前 `main`（2026-12-31）源码一致。

## 1. 三维守护（通用三维包络守卫）

### 1.1 思路

旧办法有两个漏洞：2D 水平激光雷达只看机体当前高度附近的一圈，门楣/桌沿/行人头顶都看不见；前向深度只在某一个固定距离平面上查一次，速度快时刹不住。

三维守护改成**用整张前向深度图在一个随速度伸缩的机体系扫掠盒里查点**，不做任何物体/门识别，门楣、门柱、墙、桌沿、行人头顶一视同仁。

### 1.2 常量与参数

| 名称 | 值 | 含义 |
| --- | --- | --- |
| `HALF_WIDTH` | 0.34 m | 机体半宽（含旋翼、脚架、雷达） |
| `BELOW_BODY` | 0.145 m | 机体中心到最底的包络余量 |
| `ABOVE_BODY` | 0.215 m | 机体中心到最顶的包络余量 |
| `BRAKE_ACCELERATION` | 1.25 m/s² | 估算刹车距离用的减速度 |
| `ahead` | `max(0.72, 0.43 + 0.30·v + v²/(2·1.25)) + 0.20` | 扫掠盒前向长度（v 取指令水平速度与实测水平速度的较大值） |
| 判定余量 | 左右 +0.03、上下 +0.04 | 防止深度噪声漏判 |
| 目标机排除半径 | 0.55 m | 机体系内距目标机中心 0.55 m 内的点不算障碍 |
| 最少命中点数 | 4 | 少于 4 个点当噪声忽略 |
| 低障碍判定 | `below_margin = 0.45`，返回 `min z < -0.145-0.05` | 低于机体包络的点只拦下降 |
| 近处低障碍抬升 | 最近命中 `x < 1.2 m` 时 `vz ≥ +0.35 m/s` | 暂时压过视野限高与重捕下降 |

`ahead` 随速度的典型值：停下时 0.72 m（加 0.20 后 0.92 m 为传入值）；1 m/s 约 1.13+0.20；3 m/s 约 4.93+0.20。

### 1.3 第一步：深度点投影到机体系

深度图每 2 像素采样一次，相机内参给出像素射线：

```
ray_y(u) = (cx - u) / fx          # 注意 u 增大时 y 减小
ray_z(v) = (cy - v) / fy
```

对每个满足 `isfinite(d) and d >= 0.15` 的深度点 `d`（相机安装偏移 `mount = (mx, my, mz)`）：

```
x = d + mx
y = my + ray_y(u) * d
z = mz + ray_z(v) * d
```

`x` 是沿机体前方的距离，`y` 是左右，`z` 是上下。

### 1.4 第二步：查扫掠盒

```
function corridor_obstacle(depth, rays, mount, ahead, target_body, below_margin=0):
    if depth is None or rays is None: return None
    points = []
    for (v, u) where isfinite(depth[v,u]) and depth[v,u] >= 0.15:
        d = depth[v,u]
        x = d + mount.x
        y = mount.y + ray_y(u) * d
        z = mount.z + ray_z(v) * d
        inside = (0.05 < x <= ahead)
             and (abs(y) <= HALF_WIDTH + 0.03)
             and (-BELOW_BODY - 0.04 - below_margin <= z <= ABOVE_BODY + 0.04)
        if inside and target_body is not None:
            if dist((x,y,z), target_body) <= 0.55:
                inside = false              # 目标机不算障碍
        if inside: points.append((x, y, z))

    if len(points) < 4: return None         # 噪点过滤
    return (min(x), min(z), max(z))         # 最近距离、最低、最高
```

### 1.5 第三步：控制层怎么用

在每个控制周期末尾（`guard` 开启且高度 ≥ 0.43 m）：

```
speed = max(hypot(cmd.vx, cmd.vy), measured_horizontal_speed)
ahead = max(0.72, 0.43 + 0.30*speed + speed^2 / (2*1.25)) + 0.20
hit   = corridor_obstacle(depth, rays, mount, ahead, target_in_body, below_margin=0)

# 1) 水平否决
if hit is not None and cmd.vx > 0.02:
    cmd.vx = 0
    cmd.vy = 0                       # 保留偏航和高度指令，先停水平

# 2) 低障碍：只拦下降，不拦越障（正在过门时交给门控，跳过）
if not gate and hit_low is not None and hit_low.min_z < -BELOW_BODY - 0.05:
    if cmd.vz < 0: cmd.vz = 0        # 不许再往下压
    if hit_low.min_x < 1.2:
        cmd.vz = max(cmd.vz, 0.35)   # 近处抬升
        low_clear = true             # 暂时压过视野限高 / 重捕下降

# 3) 之后叠加的高度规则（自上而下优先级递减）
#    门洞下降清除检查 → 测得门框上梁安全带 → 视野限高 view_limit
#    → 重捕下降 → 地板记忆 approach_floor → 下方测距 <0.45 m 抬升 → 高度上限
```

配套的高度规则：

- **地板记忆 `approach_floor`**：前方深度命中过的障碍顶面会记 2.6 s；只有当机体已明显高于该顶面（`position.z >= top - 0.34`，约 0.12 m 余量）时才把它当地板，阻止继续下降；低于顶面（正在门洞里）则不受影响。
- **视野限高 `visible_height`**：按目标高度、水平距离和相机内参算出"目标不掉出画面下沿"的最高高度，限制上升。
- **临时越障 `overflight`**：低障碍顶面 + 0.46 m 作为越障高度（受 4 m 上限约束），1.75 s 内有效。
- **门框上梁安全带**：测得门框时，若机体高度落在"穿门太高、越顶又不够"的危险带，强制往低（穿门）或往高（越顶）推，不留在中间蹭梁。

### 1.6 为什么这样够用

- 全向（上下左右）都查，且检查的是 **0.05 m 到刹停距离之间所有深度点**，不是单个平面；
- 不依赖门/物体分类，换场景也不用改规则；
- 只做"否决水平 + 给高度层提要求"，不负责绕行——绕行由 UAST 候选和动态避障负责，所以三层不会互相打架。

## 2. UAST 本身有没有局部避障规划？

有，而且它就是**主局部规划器**，只不过它是"学出来的候选生成 + 打分"，再用一层确定性规则挑一条能飞的。它不是全局路径规划（不建图、不算 A*/RRT）。

### 2.1 网络输出

输入：160×96 的深度（无效值修补后归一化）、40×24 目标掩膜、9 维状态（机体系速度 / 加速度 / 目标向量，按 `max_speed/6` 归一化）。

输出：15 组候选终点 + 每组一个学习打分：

- 每组端点含 (位置, 末端速度, 末端加速度) 各 3 维；
- 每组按五次多项式从当前状态（位置、速度、加速度）连到端点，在 1.3 s 时域上采 16 个点，得到轨迹与速度采样。

### 2.2 解码与排序（`UastPolicy.candidates`）

```
for each of 15 outputs (pos, v_end, a_end, score):
    pos, v_end, a_end *= max_speed / 6
    if forward(pos, goal_dir) <= 0.02: drop
    lateral = |pos_xy - forward * goal_dir|
    s = min(1, |goal_xy| / forward)
    pos *= s                                   # 把 10 m 栅格压到当前目标距离
    pos_xy = 0.65*pos_xy + 0.35*(forward*s)*goal_dir
    pos_z  = clip(0.40*pos_z + 0.60*goal_z, -0.30, 0.32)
    v_end *= s; v_end.z *= 0.40; a_end *= 0.25*s
    solve quintic boundary conditions over horizon 1.30 s
    sample velocities at 16 times
    if v_x <= 0.025 or progress <= 0.035: drop
    rank = score + 0.75 * lateral / max(forward, 0.10) - 0.10 * min(forward, |goal|)
sort by rank
```

分数越低越好：网络打分 + 偏向正前方 + 偏向靠近目标。

### 2.3 飞控侧的硬筛选（`flight_velocity.uast_tracking`）

```
for candidate in candidates:                  # 已按 rank 排序
    track = position + sample_trajectory       # 机体系 → 世界系
    if gate exists and not opening.allows_passage(track): continue
    (vx, vy) clamped by allowed speed (1.75/d or 1.45/d, 速度上限, 姿态/出画限速)
    vz = 0.22*climb + 0.78*height_cmd, clipped to [-0.28, +0.35] and ceiling
    if depth_status(cmd) blocks and cannot slow down: continue
    if gate exists and command not clear of gate: continue
    pick this candidate; cache for up to ~0.25 s
if none picked:
    try simple proportional fallback (speed ≤ 0.95, lateral gain 0.60) if depth clear
    else hold; gate handoff after 0.75 s without feasible trajectory
```

### 2.4 各层的分工

| 层 | 时间尺度 | 作用 | 会不会"生成路径" |
| --- | --- | --- | --- |
| UAST 策略 | 1.3 s，15 条候选 | 学出来的局部轨迹提议 + 打分，选最像人的那条 | 会（候选轨迹） |
| 深度扫掠片检查 `check` | 刹停距离处一个面 | UAST 候选的准入检查 | 不会，只否决 |
| 三维守护 `corridor_obstacle` | 0.05 m ~ 刹停距离的体盒 | 兜住门楣/桌沿/行人头顶/墙；停水平、交给高度层 | 不会，只否决并调高度 |
| 动态避障 `LocalAvoidance.select` | 6 个未来时刻 × 16 方向 + 绕行/后退/刹停 | 用激光点簇速度预测移动障碍，选代价最低的水平速度 | 会（速度级局部绕行） |
| 门框 / 高度规则 | 本周期 | 过门对齐、上梁安全带、限高、低障碍只拦下降 | 只约束 |

结论：**UAST 是局部规划器（候选轨迹级），动态避障是第二层局部规划（速度级）；三维守护和门框/高度规则是确定性安全层**，不生成路径，只负责否决和修正。
