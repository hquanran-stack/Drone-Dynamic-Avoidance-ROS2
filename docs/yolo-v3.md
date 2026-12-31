# V3 无人机检测实验

从 ROS 2 Humble 环境运行，在项目根目录执行。启动仿真前确认使用同一套工作区和域 73。

```bash
SHOW_DETECTION=1 SAVE_DETECTION=1 ./run_dynamic.sh
```

脚本优先加载本地 tools/office-drone-v3.onnx，其次尝试旧权重。无可用文件时会回退至颜色检测，核对 log/patrol-*/drone_target_range.log 中的加载记录。DRONE_WEIGHTS 可指定路径。TARGET_SDF 可选用另一份外观模型。SAVE_DETECTION 将每个已处理的相机帧以仿真时间命名写入对应日志的 detections 目录，长时间运行请关闭。

## 训练与复现

1. 在同域另一终端运行 `python3 tools/collect_drone.py /tmp/flight01`，每次飞行使用新目录。录制未叠加标记的 640×480 RGB。按完整的飞行批次分组。
2. 使用独立 Python 环境安装支持 GPU 的 PyTorch、torchvision、ultralytics==8.3.230、ONNX 和 OpenCV。先检查 CUDA 可用性。命令中的 flight02、flight03 需分别独立采集，可替换为原始 WebM 视频。
3. 使用以下命令准备数据和微调。基础模型为官方 yolo11n.pt。训练标签由仿真中的红色机身产生，标注目标是机身中心区域，未覆盖完整旋翼。其他机型或背景请重新标注。重复训练时以本次输出目录为准。

```bash
python tools/prepare_drone.py dataset --train /tmp/flight01 --val /tmp/flight02 --test /tmp/flight03
python tools/train_drone.py dataset/data.yaml
cp runs/office/weights/best.onnx tools/office-drone-v3.onnx
```

推理采用固定 384×384 输入、单类原始输出，经置信度和框尺寸过滤后取最高分候选，中心深度聚类用于测距。检测和深度聚类均无机身颜色条件。仅适合单目标实验。伪标签测试无法验证未出现过的机型、真实环境或不同涂装下的泛化能力。

### 增加涂装变化

首轮灰色机身跟踪间断，第二轮在训练集上随机改变机身的色相、饱和度与亮度，再微调 8 轮。验证和测试仍用原图。保留原数据目录以便读取链接。权重仅本地保存，未包含在 Git 中。

```bash
python tools/augment_drone.py dataset paint
python tools/train_drone.py paint/data.yaml runs/office/weights/best.pt
cp runs/paint/weights/best.onnx tools/office-drone-v3.onnx
```

## 本机实验记录

训练 2801 帧，验证 547 帧，测试为新飞行的 849 帧中通过筛选的 766 帧。训练与验证使用已有 V2 录像，测试使用本轮自动采集的相机原图。测试集伪标签 753 正例、13 负例，第二轮模型 mAP50 0.975、mAP50-95 0.756。以实际 ONNX 接口的 0.28 阈值和 IoU ≥ 0.5 评估，命中 719 个正例。每隔三帧抽取一张并整帧去色，250 个正例中，首轮命中 141 个，第二轮命中 233 个。未测试不同机型。

同一路线各一次，统计仿真第 3–33 秒，按时间加权。跟踪状态由跟随器报告，与单帧检测率不同。碰撞记录取整段飞行，忽略起飞时地面接触。

| 目标与检测器 | 三维测量数 | TRACKING 占比 | 平均水平距离 | 追踪机接触 |
|---|---:|---:|---:|---|
| 红色，颜色基线 | 672 | 93.4% | 2.36 m | 无 |
| 蓝色，首轮 | 634 | 88.7% | 2.78 m | 门框上沿 |
| 灰色，首轮 | 186 | 52.1% | 3.39 m | 无 |
| 灰色，第二轮 | 292 | 46.5% | 2.36 m | 西侧行人 |
| 红色，第二轮 | 633 | 89.9% | 2.31 m | 无 |

单轮结果不足以说明整体跟飞优于原颜色基线。灰色第二轮在约 20 秒后长时间丢失目标，飞行高度和视野恢复仍需验证。

## EGO 轨迹执行对照

固定第二轮权重，红色目标，开启 EGO_CONTROL。桥接器在里程计坐标系计算规划位置减实际位置，将有界速度修正叠加到非零规划速度，再转至机体坐标。修正最多 0.45 m/s，规划停止时不补速度，超过 200 ms 没收到里程计时停止向下游提交新命令。默认位置增益为 0，默认启动方式仍是 UAST。

```bash
PLANNER=ego EGO_CONTROL=1 EGO_POSITION_GAIN=0.4 SHOW_DETECTION=1 ./run_dynamic.sh
# 同域另一终端中记录最新里程计与指令的差值
python3 tools/record_ego_error.py /tmp/ego-error.csv
```

| 位置增益 | 接管位置差中位数 / P95 | TRACKING 占比 | 平均水平距离 |
|---|---|---:|---:|
| 原始桥接 | 0.57 / 1.30 m | 92.2% | 3.21 m |
| 0.85 | 0.42 / 1.86 m | 82.6% | 3.51 m |
| 0.40 | 0.37 / 1.63 m | 97.6% | 3.64 m |

位置差仅统计 EGO_TRACK 状态下的命令，按接收时最近的里程计采样。三次均无非地面接触。0.40 那次在 33 秒时与目标已相距约 7.4 米，跟踪状态并不保证跟得上。位置差中位数下降，但 P95 与跟飞距离均变差，因此未启用为默认。下一步需要统一轨迹时钟并排查过门控制交接。当前 /position_cmd 指令时间戳为系统时间量级，/wheel_odom 使用仿真时间，不能直接相减。
