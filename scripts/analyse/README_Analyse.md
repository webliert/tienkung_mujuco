# ROS2 Bag 数据处理工具链使用说明

本目录下的三个脚本协同完成 ROS2 bag 的 **录制 → 通用绘图 → 专项分析** 全流程：

| 脚本 | 职责 | 典型场景 |
|------|------|----------|
| [`rosbag_recorder.py`](#rosbag_recorderpy--实时录制) | 实时录制 ROS2 bag，监控话题活跃度 | 现场数据采集、回归测试记录 |
| [`plot_bag.py`](#plot_bagpy--通用字段绘图) | 通用字段曲线绘制，支持通配符与多话题对比 | 任意话题/字段的灵活可视化 |
| [`analyse_bag.py`](#analyse_bagpy--腿部关节专项分析) | 腿部关节跟踪误差、IMU、相位图、瞬时功率分析 | 控制器性能评估、能耗分析 |

---

## 目录

- [依赖与运行环境](#依赖与运行环境)
- [`rosbag_recorder.py` — 实时录制](#rosbag_recorderpy--实时录制)
- [`plot_bag.py` — 通用字段绘图](#plot_bagpy--通用字段绘图)
- [`analyse_bag.py` — 腿部关节专项分析](#analyse_bagpy--腿部关节专项分析)
- [典型工作流](#典型工作流)
- [常见问题](#常见问题)

---

## 依赖与运行环境

### 系统依赖

- **ROS2**（humble / jazzy 等版本均可）
- **Python 3**
- 自定义消息包 `bodyctrl_msgs`（提供 `MotorStatusMsg`、`CmdMotorCtrl`、`Imu`）

### Python 依赖

| 包 | 用途 | 必需脚本 |
|----|------|----------|
| `matplotlib` | 绘图 | 全部 |
| `numpy` | 数值处理 | 全部 |
| `scipy` | 线性插值（时间同步） | `analyse_bag.py` |

安装命令（推荐在 `tienkung_mujuco` conda 环境中执行）：

```bash
# 激活项目主环境（一次性安装全部依赖已写在项目根 requirements.txt 中）
conda activate tienkung_mujuco
pip install -r requirements.txt

# 如需单独安装本目录脚本的依赖（与 requirements.txt 内容一致）：
pip install matplotlib numpy scipy
```

> 本目录脚本所需的全部 Python 依赖已统一写入项目根 `requirements.txt`。
> 完整安装方式与 ROS2 环境配置见根 `README.md` 的"安装依赖"章节。

### 启动顺序

使用任何脚本前都应先 source ROS2 环境。**录制/绘图时**还需要 source 工作空间，以便自定义消息可用。

```bash
# 1. 激活 ROS2 基础环境
source /opt/ros/humble/setup.bash

# 2. 激活项目工作空间（提供 bodyctrl_msgs）
source ~/tienkung_mujuco/setup.bash   # 或项目自身的 install/setup.bash
```

> ⚠️ **环境未激活的典型表现**：`ros2 bag record` 找不到话题；`ros2 topic echo ... --csv` 报 `Unknown message type`；脚本输出 `Unknown topic ... skipping`。

---

## `rosbag_recorder.py` — 实时录制

### 功能定位

封装 `ros2 bag record` 命令，提供：

- 自动以时间戳命名 bag（`<bag_name>_YYYY-MM-DD_HH-MM-SS`）
- 实时显示录制时长与每个话题的活跃状态（✓ Active / ✗ No Data）
- `Ctrl+C` 优雅停止录制（`SIGINT`），确保 bag 元数据正确写入

### 命令行参数

| 参数 | 类型 | 默认值 | 说明 |
|------|------|--------|------|
| `--bag` | bool | `False` | 是否开启录制功能（**必须显式置 `True`** 才能真正录制） |
| `--bag_name` | str | `None` | Bag 名称前缀，启用录制时**必填** |
| `--topics` | str 列表 | 见下表 | 要录制的话题列表 |
| `--output_dir` | str | `scripts/analyse/bag` | 保存目录 |

> ⚠️ 注意：`--bag` 当前为 `bool` 类型，使用时需写成 `--bag true`，而非仅 `--bag`。

### 默认录制话题

```
/arm/cmd_ctrl
/arm/status
/imu/status
/leg/cmd_ctrl
/leg/status
```

### 实时状态显示

录制过程中，终端会以 0.5s 刷新一次的频率显示：

```
  录制中... PID: 12345

  录制时长: 00:01:23

  话题状态:
    arm/cmd_ctrl        ✓ Active
    arm/status          ✓ Active
    imu/status          ✓ Active
    leg/cmd_ctrl        ✓ Active
    leg/status          ✗ No Data

  按 Ctrl+C 停止录制
```

活跃判断标准：监控线程每 1s 调用一次 `ros2 topic echo <topic> --once`，若返回 `header:` 则视为活跃。

### 使用示例

#### 基础录制

```bash
python scripts/analyse/rosbag_recorder.py --bag true --bag_name first_test
# 结果保存到 scripts/analyse/bag/first_test_2026-05-25_15-54-33/
```

#### 自定义话题子集

```bash
python scripts/analyse/rosbag_recorder.py \
  --bag true \
  --bag_name leg_only \
  --topics /leg/cmd_ctrl /leg/status /imu/status
```

#### 自定义输出目录

```bash
python scripts/analyse/rosbag_recorder.py \
  --bag true \
  --bag_name home_test \
  --output_dir /data/bags
# 结果保存到 /data/bags/home_test_<timestamp>/
```

### 注意事项

- **必须使用 `Ctrl+C`** 停止录制，直接关闭终端可能导致 bag 元数据损坏
- Bag 目录一旦创建就**不要改名**，后续脚本依赖路径访问其中的 `.db3` 文件
- 录制过程中如果某个话题一直显示 `No Data`，请先 `ros2 topic list` 确认话题存在并已发布

---

## `plot_bag.py` — 通用字段绘图

### 功能定位

通用可视化工具，通过 `topic:field` 语法灵活指定要绘制的字段，支持：

- 任意数量的字段并行绘制
- 数组通配符（一次画所有电机）
- 多话题对比（如指令 vs 实际位置）
- 自动时长检测
- Y 轴范围限制

### 命令行参数

| 参数 | 类型 | 默认值 | 说明 |
|------|------|--------|------|
| `--bag` | str | **必填** | bag 目录路径 |
| `--plot` | str | **必填（可重复）** | 绘图规格 `topic:field` |
| `--duration` | int | `0` | 播放时长（秒），`0` = 自动检测完整 bag |
| `--output` | str | `None` | 输出图片路径，不指定则弹出窗口显示 |
| `--y-range` | float ×2 | `None` | Y 轴范围 `min max` |
| `--debug` | flag | `False` | 启用调试输出（打印 CSV 头部与前几行） |

### 支持的话题

| 话题 | 消息类型 | 可用字段 |
|------|----------|----------|
| `/arm/status` | `MotorStatusMsg` | `status[].name`, `status[].pos`, `status[].speed`, `status[].current`, `status[].temperature`, `status[].error` |
| `/leg/status` | `MotorStatusMsg` | 同上 |
| `/arm/cmd_ctrl` | `CmdMotorCtrl` | `cmds[].name`, `cmds[].kp`, `cmds[].kd`, `cmds[].pos`, `cmds[].spd`, `cmds[].tor` |
| `/leg/cmd_ctrl` | `CmdMotorCtrl` | 同上 |
| `/imu/status` | `Imu` | `orientation.{w,x,y,z}`, `angular_velocity.{x,y,z}`, `linear_acceleration.{x,y,z}`, `euler.{roll,pitch,yaw}` |

### 字段路径语法

```
# 1. 数组下标 —— 单个电机
status[0].pos                 # status 数组下标 0 的位置

# 2. 通配符 —— 一次性画所有电机（每个元素一条曲线）
status[*].pos                 # 生成 status[0].pos ... status[7].pos 共 8 条曲线

# 3. 嵌套字段 —— 直接访问 IMU 子字段
euler.roll                    # IMU 的 roll 角
angular_velocity.x            # IMU 角速度 X 分量

# 4. 多话题 —— 通过 --plot 重复指定多次
/arm/cmd_ctrl:cmds[0].pos     # 指令位置
/arm/status:status[0].pos     # 实际位置
```

### 内部机制（了解即可）

1. 启动 `ros2 bag play` 后台播放
2. 对每个 `--plot` 指定的话题启动一个 `ros2 topic echo <topic> <type> --csv` 子进程
3. 通过 `stdbuf -oL` 强制行缓冲，确保 CSV 流实时可读
4. 按消息类型的预定义字段表（`MSG_FIELD_LAYOUT`）解析 CSV 列
5. 时长到期后终止所有子进程，整理数据绘图

### 使用示例

#### 单电机位置曲线

```bash
python scripts/analyse/plot_bag.py \
  --bag scripts/analyse/bag/first_test_2026-05-25_15-54-33 \
  --plot /arm/status:status[0].pos \
  --output scripts/analyse/output/arm_pos_0.png
```

#### 所有 8 个电机的位置（通配符）

```bash
python scripts/analyse/plot_bag.py \
  --bag scripts/analyse/bag/first_test_2026-05-25_15-54-33 \
  --plot /arm/status:status[*].pos \
  --output scripts/analyse/output/arm_all_pos.png
```

#### 指令 vs 实际位置对比

```bash
python scripts/analyse/plot_bag.py \
  --bag scripts/analyse/bag/first_test_2026-05-25_15-54-33 \
  --plot /leg/cmd_ctrl:cmds[0].pos \
  --plot /leg/status:status[0].pos \
  --output scripts/analyse/output/leg_compare.png
```

#### IMU 三个欧拉角

```bash
python scripts/analyse/plot_bag.py \
  --bag scripts/analyse/bag/first_test_2026-05-25_15-54-33 \
  --plot /imu/status:euler.roll \
  --plot /imu/status:euler.pitch \
  --plot /imu/status:euler.yaw \
  --output scripts/analyse/output/imu_euler.png
```

#### 限制 Y 轴范围

```bash
python scripts/analyse/plot_bag.py \
  --bag scripts/analyse/bag/first_test_2026-05-25_15-54-33 \
  --plot /arm/status:status[0].pos \
  --y-range -0.5 0.5
```

#### 自动检测完整 bag 时长

```bash
python scripts/analyse/plot_bag.py \
  --bag scripts/analyse/bag/first_test_2026-05-25_15-54-33 \
  --plot /leg/status:status[*].pos \
  --duration 0
```

> `--duration 0` 会调用 `ros2 bag info` 读取 bag 时长后自动播放完整数据。

#### 调试模式

```bash
python scripts/analyse/plot_bag.py \
  --bag scripts/analyse/bag/first_test_2026-05-25_15-54-33 \
  --plot /arm/status:status[0].pos \
  --debug
```

调试模式会打印：
- 每个话题接收到的 CSV 行数
- 前 3 行原始 CSV 内容
- 解析后的字段表头

---

## `analyse_bag.py` — 腿部关节专项分析

### 功能定位

针对腿部关节（`/leg/cmd_ctrl` + `/leg/status` + `/imu/status`）的专项分析工具，**自动生成一张包含 5 个子图的综合分析图**，并打印跟踪误差 RMSE。

### 命令行参数

| 参数 | 类型 | 默认值 | 说明 |
|------|------|--------|------|
| `--bag` | str | `scripts/analyse/bag/first_test_2026-05-25_15-54-33` | bag 目录路径 |
| `--duration` | int | `10` | 播放时长（秒） |
| `--output` | str | `None` | 输出目录（生成 `bag_analysis.png`），不指定则只弹窗显示 |

### 腿部关节 ID 映射

脚本内置以下关节 ID ↔ 名称 映射（**目前仅分析这 4 个主关节**）：

| ID | 名称 |
|----|------|
| 51 | `hip_roll_l` |
| 52 | `hip_pitch_l` |
| 53 | `hip_yaw_l` |
| 54 | `knee_pitch_l` |
| 61 | `hip_roll_r` |
| 62 | `hip_pitch_r` |
| 63 | `hip_yaw_r` |
| 64 | `knee_pitch_r` |

`ANALYZE_JOINTS = [52, 54, 62, 64]` —— 即只分析左右腿的 **hip_pitch** 与 **knee_pitch**。

如需分析其他关节，请修改源码中的 `ANALYZE_JOINTS`。

### 关键算法

1. **时间同步与插值**
   - `cmd` 话题频率与 `status` 话题频率通常不同（典型情况 `cmd` 高于 `status`）
   - 以 `status` 时间戳为基准，使用 `scipy.interpolate.interp1d` 对 `cmd.pos` 做线性插值
   - 计算 `error = cmd_interp - status`

2. **跟踪误差 RMSE**
   ```
   RMSE = sqrt(mean(error²))
   ```
   在终端打印每个被分析关节的 RMSE（单位 rad）。

3. **相位图（Phase Plot）**
   - 横轴：关节位置（rad），纵轴：关节速度（rad/s）
   - 分别对左腿 `(hip_pitch_l, knee_pitch_l)`、右腿 `(hip_pitch_r, knee_pitch_r)` 绘制

4. **瞬时功率（CoT 近似）**
   - `power = speed × current`（注意：脚本中 `arr[:, 2]` 是 speed、`arr[:, 3]` 是 current）
   - 绘制 4 个主关节的功率随时间变化曲线

### 输出图表布局

```
┌─────────────────────────────────────────────┐
│  Tracking Error (cmd_pos - status_pos)      │  ← 5×2 grid[0,:] 全宽
├──────────────────────┬──────────────────────┤
│  IMU Roll Angle      │  IMU Pitch Angle     │  ← grid[1,0] & [1,1]
├──────────────────────┼──────────────────────┤
│  Phase: left leg     │  Phase: right leg    │  ← grid[2,0] & [2,1]
├─────────────────────────────────────────────┤
│  CoT - Instantaneous Power                  │  ← grid[3,:] 全宽
└─────────────────────────────────────────────┘
```

### 使用示例

#### 默认参数（10 秒）

```bash
python scripts/analyse/analyse_bag.py
# 使用默认 bag 路径: scripts/analyse/bag/first_test_2026-05-25_15-54-33
# 注：默认 --bag 路径相对当前工作目录，需在仓库根执行
```

#### 指定 bag 与时长

```bash
python scripts/analyse/analyse_bag.py \
  --bag scripts/analyse/bag/leg_only_2026-05-26_10-00-00 \
  --duration 30
```

#### 导出分析图

```bash
python scripts/analyse/analyse_bag.py \
  --bag scripts/analyse/bag/leg_only_2026-05-26_10-00-00 \
  --duration 30 \
  --output scripts/analyse/output
# 产出 scripts/analyse/output/bag_analysis.png
```

### 典型输出（终端）

```
Loading bag from scripts/analyse/bag/leg_only_2026-05-26_10-00-00...
Collected 500 cmd_lines, 500 status_lines, 500 imu_lines
Loaded cmd_ctrl: 4 joints
Loaded status: 4 joints
Loaded IMU: 500 messages

Tracking Error RMSE:
  hip_pitch_l: 0.012345 rad
  knee_pitch_l: 0.008765 rad
  hip_pitch_r: 0.011987 rad
  knee_pitch_r: 0.009123 rad

Saved plot to scripts/analyse/output/bag_analysis.png
```

---

## 典型工作流

下面是一个完整的端到端示例：现场采集 → 快速浏览 → 专项分析。

```bash
# === 步骤 1: source 环境 ===
source /opt/ros/humble/setup.bash
source ~/tienkung_mujuco/setup.bash

# === 步骤 2: 录制数据 ===
python scripts/analyse/rosbag_recorder.py \
  --bag true \
  --bag_name walk_test
# 录制完成后 Ctrl+C 停止，结果保存到 scripts/analyse/bag/walk_test_<timestamp>/

# === 步骤 3: 通用绘图 - 快速查看所有腿部电机位置 ===
BAG=$(ls -td scripts/analyse/bag/walk_test_* | head -1)
python scripts/analyse/plot_bag.py \
  --bag "$BAG" \
  --plot /leg/status:status[*].pos \
  --output scripts/analyse/output/leg_all_pos.png

# === 步骤 4: 通用绘图 - 对比指令与实际 ===
python scripts/analyse/plot_bag.py \
  --bag "$BAG" \
  --plot /leg/cmd_ctrl:cmds[0].pos \
  --plot /leg/status:status[0].pos \
  --output scripts/analyse/output/leg_compare.png

# === 步骤 5: 专项分析 - 跟踪误差 + IMU + 相位图 + 功率 ===
python scripts/analyse/analyse_bag.py \
  --bag "$BAG" \
  --duration 0 \
  --output scripts/analyse/output
# 产出 scripts/analyse/output/bag_analysis.png
```

---

## 常见问题

### Q1: 报错 `xxx is not a valid directory` 或 `No .db3 file found`

- 检查 `--bag` 传入的路径是否指向**录制的输出目录**（包含 `*.db3` 与 `metadata.yaml` 的目录），而不是上层目录
- 用 `ls <bag_path>` 确认目录下存在 `.db3` 文件

### Q2: `plot_bag.py` 报错 `Unknown topic ... skipping`

源码内置的话题类型映射仅覆盖 `/arm/*`、`/leg/*`、`/imu/status`。如需支持其他话题，请编辑 `_get_msg_type` 方法添加映射：

```python
type_map = {
    '/your/topic': 'your_pkg/msg/YourMsg',
    ...
}
```

同时还需在 `MSG_FIELD_LAYOUT` 中定义该消息的字段布局。

### Q3: 数据量很大时 `--duration 0` 自动检测很慢

`ros2 bag info` 在大型 bag 上耗时较长。如已知时长可直接指定，例如 `--duration 120`。

### Q4: `analyse_bag.py` 提示 `No status data loaded`

- 确认 bag 中确实录制了 `/leg/status`（可 `ros2 bag info <bag>` 查看话题列表）
- 确认录制时电机控制器已上电并发布数据
- 尝试增大 `--duration`

### Q5: 图中曲线断裂/缺失点

`plot_bag.py` / `analyse_bag.py` 依赖 `ros2 topic echo --csv` 流式输出，若录制时话题中断过久（>2s 无消息），回放时会话启动可能错过首部数据。这是预期行为，不会影响整体分析。

### Q6: matplotlib 弹窗无法显示

SSH 远程使用且无 X11 转发时，需要：

- 方案 A：使用 `--output` 将图保存到本地再下载查看
- 方案 B：配置 X11 转发（`ssh -X user@host`）或使用 VNC
- 方案 C：脚本启动前设置 `export MPLBACKEND=Agg`（但会禁用所有 `plt.show()`）

### Q7: `analyse_bag.py` 的 TkAgg 后端报错

`analyse_bag.py` 强制使用 `TkAgg` 后端（`matplotlib.use('TkAgg')`）。若系统无 Tk：

```bash
# Ubuntu/Debian
sudo apt install python3-tk
```

---

## 附录：消息结构参考

### `MotorStatusMsg` (`/arm/status`、`/leg/status`)

```
std_msgs/Header header
  uint32 sec
  uint32 nanosec
  string  frame_id
MotorStatus[] status              # 数组，每个元素含 6 字段
  uint16 name                     # 电机 ID（如 11、52、64）
  float64 pos                     # 位置（rad）
  float64 speed                   # 速度（rad/s）
  float64 current                 # 电流（A）
  float64 temperature             # 温度（℃）
  int32   error                   # 错误码
```

### `CmdMotorCtrl` (`/arm/cmd_ctrl`、`/leg/cmd_ctrl`)

```
std_msgs/Header header
CmdMotor[] cmds                   # 数组，每个元素含 6 字段
  uint16 name                     # 电机 ID
  float64 kp                      # 位置环 P 增益
  float64 kd                      # 位置环 D 增益
  float64 pos                     # 目标位置（rad）
  float64 spd                     # 前馈速度（rad/s）
  float64 tor                     # 前馈力矩（Nm）
```

### `Imu` (`/imu/status`)

```
std_msgs/Header header
geometry_msgs/Quaternion orientation       {x, y, z, w}
geometry_msgs/Vector3   angular_velocity   {x, y, z}
geometry_msgs/Vector3   linear_acceleration{x, y, z}
Euler                  euler              {roll, pitch, yaw}  # 自定义字段
int32                  error
float64[]              angular_velocity_covariance[9]
float64[]              orientation_covariance[9]
float64[]              linear_acceleration_covariance[9]
```

---

如需扩展本工具链（例如支持新的消息类型、添加新分析指标），请参考各脚本内部的 `MSG_FIELD_LAYOUT` / `LEG_JOINT_NAMES` / `ANALYZE_JOINTS` 等配置常量。
