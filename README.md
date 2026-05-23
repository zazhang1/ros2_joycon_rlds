# ros2_joycon_rlds

本项目基于上海交通大学林博士ROS1版本改写，适配于Ubuntu22.04,ROS2,并新增了手动录制功能，由手柄X键控制
ROS1版本：https://github.com/DorayakiLin/ros_joycon_rlds
ROS2 Humble 下的 JoyCon + xArm + 双目相机 + episode 录制流水线。

## 功能概览

- `xarm_joycon_node`
  - 读取右手 JoyCon 控制量
  - 求解 IK 并发布：
    - `/robot_state` (`std_msgs/Float64MultiArray`)
    - `/robot_action` (`std_msgs/Float64MultiArray`)
  - 按下 JoyCon `X` 键时发布 `/record_toggle` (`std_msgs/Empty`)
  - `control_real:=true` 时下发真实机械臂控制
- `cam_pub_node`
  - 采集两路相机并发布：
    - `/cam_1` (`sensor_msgs/Image`)
    - `/cam_2` (`sensor_msgs/Image`)
- `episode_recorder_node`
  - 订阅相机和状态/动作 topic
  - 图像中心裁剪后统一为 `448x448`
  - 保存为 `npz` 或 `rlds` 格式
  - 可选桌面录屏（`ffmpeg`）


## Demo展示


https://github.com/user-attachments/assets/6346a762-0956-43e7-85f9-8a2611469504


## 目录结构

```text
ros2_joycon_rlds/
├── src/xarm_sys/                         # ROS2 包（包名: xarm_sys_ros2）
│   ├── xarm_joycon_node.py
│   ├── cam_pub_node.py
│   ├── episode_recorder_node.py
│   ├── launch/xarm_joycon_rlds.launch.py
│   └── scripts/xarm_joycon/              # 依赖的 JoyCon/IK/MuJoCo/xArm 代码
├── demos/                                # 默认数据输出目录
└── run_all_nodes_ros2.sh                 # 一键启动脚本
```

## 环境要求

- Ubuntu 22.04
- ROS2 Humble
- Python 3.10
- OpenCV + `cv_bridge`
- MuJoCo Python 包
- `num2words`
- 可选：`ffmpeg`（录屏）
- 可选：`espeak-ng`（语音提示）

说明：
- `xarm_joycon_node` 运行时会动态导入 `XARM_JOYCON_ROOT` 下的 `joyconrobotics`、`lerobot_kinematics`、`xarm` 代码。
- 若你不使用旧工程路径，务必设置 `XARM_JOYCON_ROOT` 到本仓库内目录（见下文）。

## 环境配置指令

### 方案 A：直接复用仓库内现有 conda 环境（推荐）

仓库内已存在环境路径：`/data/ros2_joycon_rlds/.conda/envs/ros2joy`。

```bash
source ~/miniconda3/etc/profile.d/conda.sh
cd /data/ros2_joycon_rlds
conda activate /data/ros2_joycon_rlds/.conda/envs/ros2joy
export PYTHONNOUSERSITE=1

source /opt/ros/humble/setup.bash
```

已确认该环境可导入的关键包版本（`PYTHONNOUSERSITE=1`）：

- Python `3.10.20`
- `numpy==1.26.4`
- `opencv-python==4.11.0`
- `mujoco==3.1.6`
- `tensorflow==2.15.1`

### 方案 B：从零创建 conda 环境

```bash
source ~/miniconda3/etc/profile.d/conda.sh
cd /data/ros2_joycon_rlds

conda create -y -p /data/ros2_joycon_rlds/.conda/envs/ros2joy python=3.10
conda activate /data/ros2_joycon_rlds/.conda/envs/ros2joy
export PYTHONNOUSERSITE=1

pip install --upgrade pip
pip install \
  numpy==1.26.4 \
  opencv-python==4.11.0 \
  mujoco==3.1.6 \
  pynput==1.7.7 \
  spatialmath-python \
  spatialgeometry \
  scipy \
  ansitable \
  progress \
  typing_extensions \
  tqdm \
  feetech-servo-sdk \
  num2words \
  tensorflow==2.15.1 \
  rlds
```

可选系统依赖：

```bash
sudo apt-get update
sudo apt-get install -y ffmpeg espeak-ng
```

## 构建

```bash
cd /data/ros2_joycon_rlds

# 如果使用本仓库内置依赖代码（推荐）
export XARM_JOYCON_ROOT=/data/ros2_joycon_rlds/src/xarm_sys/scripts/xarm_joycon

source /opt/ros/humble/setup.bash
colcon build --packages-select xarm_sys_ros2 --symlink-install
source install/setup.bash
```

## 快速启动

```bash
cd /data/ros2_joycon_rlds
export XARM_JOYCON_ROOT=/data/ros2_joycon_rlds/src/xarm_sys/scripts/xarm_joycon
source /opt/ros/humble/setup.bash
source install/setup.bash

ros2 launch xarm_sys_ros2 xarm_joycon_rlds.launch.py \
  xarm_ip:=192.168.1.233 \
  control_real:=true \
  cam1_index:=0 \
  cam2_index:=2 \
  save_dir:=/data/ros2_joycon_rlds/demos \
  save_format:=npz
```

等价脚本：

```bash
./run_all_nodes_ros2.sh
```

## 录制模式

### 手动开关录制（默认）

- `manual_toggle_mode:=true`（默认）
- 通过 `/record_toggle` 开关录制
- 当前实现中，`/record_toggle` 由 JoyCon `X` 键触发
- 单次录制结束后会立即保存一个 episode

### 定时批量录制

- 设 `manual_toggle_mode:=false` 后，`episode_recorder_node` 进入定时模式
- 定时模式参数：`num_episodes`、`record_duration`、`rest_duration`
- 这三个参数未在 launch 文件中暴露，建议单独启动 recorder：

```bash
ros2 run xarm_sys_ros2 episode_recorder_node --ros-args \
  -p manual_toggle_mode:=false \
  -p num_episodes:=20 \
  -p record_duration:=60 \
  -p rest_duration:=10 \
  -p save_dir:=/data/ros2_joycon_rlds/demos \
  -p save_format:=npz
```

## Launch 参数

`xarm_joycon_rlds.launch.py` 支持：

- `xarm_ip`：xArm IP，默认 `192.168.1.199`
- `control_real`：是否下发实机控制，默认 `false`
- `cam1_index`：相机 1 索引，默认 `4`
- `cam2_index`：相机 2 索引，默认 `10`
- `save_dir`：数据保存目录，默认 `/data/ros2_joycon_rlds/demos`
- `manual_toggle_mode`：手动开关录制，默认 `true`
- `screen_recording_enabled`：是否录屏，默认 `true`
- `save_format`：`npz` 或 `rlds`，默认 `npz`

## Recorder 额外参数

`episode_recorder_node` 还支持（launch 未暴露）：

- `num_episodes`（默认 `100`）
- `record_duration`（默认 `90` 秒）
- `rest_duration`（默认 `30` 秒）
- `continue_recording`（默认 `true`，自动续号）
- `screen_recording_fps`（默认 `30`）

## 数据格式

### NPZ（默认）

输出文件：`<save_dir>/lerobot_episode_<N>.npz`

字段：

- `image_1`: `uint8`, 形状 `[T, 448, 448, 3]`
- `image_2`: `uint8`, 形状 `[T, 448, 448, 3]`
- `state`: `float64`, 形状 `[T, 7]`（6 关节角度[deg] + 夹爪）
- `action`: `float64`, 形状 `[T, 7]`（目标 6 关节角度[deg] + 目标夹爪）

### RLDS

输出目录：`<save_dir>/lerobot_episode_<N>/`

- 每个 step 包含：
  - `observation.image_1`（JPEG bytes）
  - `observation.image_2`（JPEG bytes）
  - `observation.state`
  - `action`
  - `is_first / is_last / is_terminal`

### 录屏

若启用录屏，输出：

- `<save_dir>/videos/lerobot_episode_<N>.mp4`

## 常见问题

1. `ModuleNotFoundError: lerobot_kinematics` 或 `joyconrobotics`
   - 检查 `XARM_JOYCON_ROOT` 是否正确指向 `.../src/xarm_sys/scripts/xarm_joycon`
2. 相机打不开（`Cannot open camera index ...`）
   - 调整 `cam1_index`/`cam2_index`，确认设备节点和权限
3. 没有录屏文件
   - 安装 `ffmpeg`，并确保 `DISPLAY` 可用（X11）
4. `No data recorded, skipping save`
   - 录制期间没有同时收到图像和 state/action；先检查 `/cam_1`、`/cam_2`、`/robot_state`、`/robot_action`
5. `control_real:=false` 但仍需要机械臂在线
   - 当前实现初始化阶段会连接 xArm（即使不下发实机控制）
