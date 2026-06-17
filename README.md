# MuJoCo DEX 机器人仿真项目

本项目是基于 MuJoCo 物理引擎的机器人仿真环境，支持天工系列人形机器人的仿真和控制。

## 项目结构

```
.
├── README.md                # 项目说明文档
├── requirements.txt         # Python 依赖列表（pip install -r requirements.txt）
├── lib                      # 离线安装包
│   ├── 22                   # Ubuntu 22.04 (ros-humble-bodyctrl-msgs .deb + sptlib .whl)
│   └── 24                   # Ubuntu 24.04 (ros-jazzy-bodyctrl-msgs .deb + sptlib .whl)
├── resources                # 机器人模型文件
│   ├── evt2                 # EVT2 机器人模型
│   ├── tienkung2_lite       # 天工2.0 Lite 机器人模型
│   ├── tiangong2_pro        # 天工2.0 Pro 机器人模型
│   ├── tiangong3            # 天工3.0 机器人模型
│   └── terrain              # 地形高程图等资源
└── scripts                      # Python 脚本目录
    ├── convert_xml.py           # URDF 到 XML 转换工具
    ├── elastic_band.py          # 弹性带控制器
    ├── terrain_generator.py     # 地形场景生成工具
    ├── simulator_view_asyn.py   # 异步仿真器（支持 ROS2）
    └── analyse/                 # ROS Bag 分析工具
        ├── analyse_bag.py
        ├── plot_bag.py
        ├── rosbag_recorder.py
        └── README_Analyse.md
```

## 安装依赖

### Python 依赖（推荐使用 conda 虚拟环境）

```bash
# 1. 创建并激活 conda 环境（环境名按需修改）
conda create -n tienkung_mujuco python=3.10 -y
conda activate tienkung_mujuco

# 2. 一键安装全部 Python 依赖
pip install -r requirements.txt
```

> 如果 `analyse_bag.py` 报 Tkinter 错误（matplotlib TkAgg 后端），需安装系统包：
> ```bash
> sudo apt install python3-tk
> ```

### ROS2 依赖（apt 安装）

ROS2 自带包（`rclpy`、`launch` 等）随 ROS2 基础安装一起提供，请先按官方文档安装 ROS2：

- ROS2 Jazzy (Ubuntu 24.04): <https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html>
- ROS2 Humble (Ubuntu 22.04): <https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html>

自定义消息包 `bodyctrl_msgs` 通过项目自带的 .deb 安装：

```bash
# ros2 = jazzy (Ubuntu 24.04)
sudo dpkg -i lib/24/ros-jazzy-bodyctrl-msgs_0.0.0-0noble_amd64.deb

# ros2 = humble (Ubuntu 22.04)
sudo dpkg -i lib/22/ros-humble-bodyctrl-msgs_0.0.0-0jammy_amd64.deb
```

## 支持的机器人模型

| 模型名称         | 配置参数        | 说明                     |
| ---------------- | --------------- | ------------------------ |
| `evt2`           | `full`          | EVT2 全配置人形机器人    |
| `tienkung2_lite` | `tienkung_lite` | 天工2.0 Lite（20自由度） |
| `tiangong2_pro`  | `tiangong2_pro` | 天工2.0 Pro（完整配置）  |
| `tg3`            | `full`          | 天工3.0 人形机器人       |
| `tg3_terrain`    | `full`          | 天工3.0 地形测试场景     |

---

## 使用方法

### 异步仿真（支持 ROS2）

```bash
# ROS2 Jazzy
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=your_domain_id
python scripts/simulator_view_asyn.py --model <model_name> --config <config_name>

# ROS2 Humble
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=your_domain_id
python scripts/simulator_view_asyn.py --model <model_name> --config <config_name>
```

### 命令行参数

| 参数       | 缩写 | 可选值                                         | 说明           |
| ---------- | ---- | ---------------------------------------------- | -------------- |
| `--model`  | `-m` | `evt2`, `tienkung2_lite`, `tiangong2_pro`, `tg3`, `tg3_terrain` | 选择机器人模型 |
| `--config` | `-c` | `full`, `21`, `tienkung_lite`, `tiangong2_pro` | 选择机器人配置 |

### 示例命令

```bash
# 激活环境
conda activate tienkung_mujuco

# 启动 EVT2 仿真
python scripts/simulator_view_asyn.py --model evt2 --config full

# 启动天工2.0 Lite 仿真
python scripts/simulator_view_asyn.py --model tienkung2_lite --config tienkung_lite

# 启动天工2.0 Pro 仿真
python scripts/simulator_view_asyn.py --model tiangong2_pro --config tiangong2_pro

# 启动天工3.0 仿真
python scripts/simulator_view_asyn.py --model tg3 --config full
```

### 地形测试场景

项目内置一组综合地形测试场地，包含：

- 三档楼梯：台阶高度 8cm / 12cm / 18cm，每档含上楼梯与下楼梯首尾相连
- 三档上下坡：坡度 10° / 20° / 30°，每档含上坡与下坡首尾相连
- 梅花桩：交错排列圆柱踏桩
- 随机起伏地形：Perlin 风格高度场
- 随机路面：随机高度与姿态的路面砖块

地形场景使用 **tiangong3 (tg3)** 机器人，生成与加载方式：

```bash
# 生成地形
python scripts/terrain_generator.py
# 地形场景
# 机器人出生点在场地原点，沿 +X 方向依次经过：起伏地形 → 随机路面 → 梅花桩 → 楼梯 → 上下坡。

# 以 ros2 = humble 为例
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=your_domain_id
python scripts/simulator_view_asyn.py -m tg3_terrain
```

---

## 主要功能

### 1. 机器人模型
- 包含多款天工系列机器人模型（EVT2、天工2.0 Lite/Pro、天工3.0）
- 支持腿部、腰部和手臂关节控制
- 集成 IMU 传感器和关节传感器

### 2. 控制系统
- 支持位置控制和力矩控制模式
- 实现 PVD（位置-速度-力矩）混合控制器
- 提供传感器数据读取接口

### 3. 仿真功能
- 实时物理仿真
- 3D 可视化显示
- 数据记录和绘图功能
- ROS2 集成支持（通过 simulator_view_asyn.py）

---

## ROS2 话题接口

### 订阅话题（控制指令）
| 话题名称          | 消息类型       | 说明         |
| ----------------- | -------------- | ------------ |
| `/arm/cmd_ctrl`   | `CmdMotorCtrl` | 手臂控制指令 |
| `/leg/cmd_ctrl`   | `CmdMotorCtrl` | 腿部控制指令 |
| `/waist/cmd_ctrl` | `CmdMotorCtrl` | 腰部控制指令 |

### 发布话题（状态反馈）
| 话题名称        | 消息类型         | 说明           |
| --------------- | ---------------- | -------------- |
| `/arm/status`   | `MotorStatusMsg` | 手臂关节状态   |
| `/leg/status`   | `MotorStatusMsg` | 腿部关节状态   |
| `/waist/status` | `MotorStatusMsg` | 腰部关节状态   |
| `/imu/status`   | `Imu`            | IMU 传感器数据 |

---

## 键盘控制

| 按键         | 功能                      |
| ------------ | ------------------------- |
| `End`        | 切换控制模式（力控/位控） |
| `NumLock`    | 暂停/继续仿真             |
| `↑` (上箭头) | 升起机器人                |
| `↓` (下箭头) | 降下机器人                |
| `ESC`        | 释放机器人，可自由运动    |

---

## 控制模式

### 1. 力矩控制模式（默认）
- 直接输出关节力矩
- 适合高级控制算法
- 需要自己实现控制器

### 2. 位置控制模式
- 使用位置控制器
- 适合简单的轨迹跟踪
- 按 `End` 键切换

---

## 传感器数据

### IMU 传感器
- **方向**：四元数格式 `(w, x, y, z)`
- **角速度**：三轴角速度 `(x, y, z)`
- **线性加速度**：三轴加速度 `(x, y, z)`

### 关节传感器
- **位置**：关节角度 (rad)
- **速度**：角速度 (rad/s)
- **力矩**：关节力矩 (N·m)

---

## 机器人对比

| 特性       | TienKung2 Lite | Tiangong2 Pro | EVT2       |
| ---------- | -------------- | ------------- | ---------- |
| 总自由度   | 20             | 30            | 32+        |
| 腰部关节   | ❌ 无           | ✅ 有 (1个)    | ✅ 有 (3个) |
| 头部关节   | ❌ 无           | ✅ 有 (3个)    | ✅ 有 (3个) |
| 手腕关节   | ❌ 无           | ✅ 有 (4个)    | ✅ 有 (4个) |
| 手臂自由度 | 4              | 7             | 7          |
| 适用场景   | 基础行走/操作  | 完整仿人操作  | 全功能仿人 |

---

## 常见问题

### Q1: 启动时报错找不到模型文件
**解决方案**：确保在正确的目录下运行命令

### Q2: ROS2 话题无法通信
**解决方案**：
1. 检查 ROS2 环境是否正确加载
2. 确认 `ROS_DOMAIN_ID` 设置一致
3. 使用 `ros2 topic list` 查看话题列表

### Q3: 仿真画面卡顿
**解决方案**：
1. 降低仿真时间步长
2. 关闭其他占用 GPU 的程序
3. 检查系统资源使用情况

### Q4: 机器人摔倒或不稳定
**解决方案**：
1. 检查控制参数是否合理
2. 确认初始姿态是否正确
3. 使用弹性带辅助站立（默认启用）

---

## 开发建议

1. **控制算法开发**：建议从简单的 PD 控制开始
2. **步态规划**：可参考现有步态算法进行适配
3. **传感器融合**：利用 IMU 数据进行状态估计
4. **实时性要求**：控制频率建议 100Hz 以上

---

## 相关资源

- MuJoCo 官方文档：https://mujoco.readthedocs.io/
- ROS2 Humble 文档：https://docs.ros.org/en/humble/
- ROS2 Jazzy 文档：https://docs.ros.org/en/jazzy/

---

**更新日期**：2026-06-17
**维护者**：webliert
