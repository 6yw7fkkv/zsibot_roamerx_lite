# ZsiBot RoamerX Lite 部署指南

本文档提供了 ZsiBot RoamerX Lite 导航系统的完整部署流程。

---

## 目录

1. [系统要求](#1-系统要求)
2. [快速部署](#2-快速部署)
3. [详细步骤](#3-详细步骤)
4. [配置说明](#4-配置说明)
5. [常见问题](#5-常见问题)

---

## 1. 系统要求

### 硬件要求

| 硬件 | 推荐配置 | 最低配置 |
|------|---------|---------|
| 处理器 | NVIDIA Jetson Xavier NX (8GB+) | NVIDIA Jetson Nano (4GB) |
| 内存 | 8GB LPDDR4 | 4GB LPDDR4 |
| 存储 | 64GB eMMC/SSD | 32GB eMMC |
| 网络 | 千兆以太网 | 百兆以太网 |
| 传感器 | LiDAR (16线+)、IMU | LiDAR (8线) |

### 软件要求

| 软件 | 版本 |
|------|------|
| Ubuntu | 20.04 Focal |
| NVIDIA JetPack | 4.6+ |
| ROS 2 | Humble Hawksbill |
| CUDA | 10.2+ (可选) |
| Python | 3.8+ |

---

## 2. 快速部署

### 一键部署脚本

```bash
# 进入项目目录
cd /path/to/zsibot_roamerx_lite

# 赋予执行权限
chmod +x script/deploy.sh

# 运行部署（完整）
./script/deploy.sh

# 或使用参数
./script/deploy.sh --use-cuda --cuda-arch sm_87
./script/deploy.sh --skip-build   # 只做配置
```

### 手动部署

```bash
# 1. 安装 ROS 2
sudo apt update
sudo apt install ros-humble-desktop ros-humble-navigation2 ros-humble-nav2-bringup ros-dev-tools

# 2. 安装依赖
sudo apt install libopencv-dev liblcm-dev python3-colcon-common-extensions

# 3. 编译
cd /path/to/zsibot_roamerx_lite
source /opt/ros/humble/setup.bash
colcon build --cmake-args -DFOR_3588=ON

# 4. 启动
source install/setup.bash
ros2 launch robot_navigo navigation_bringup.launch.py \
    platform:=XG3588 \
    mc_controller_type:=RL_TRACK_VELOCITY \
    communication_type:=UDP \
    map:=/path/to/map.yaml
```

---

## 3. 详细步骤

### 步骤 1: 环境准备

#### 1.1 安装 ROS 2 Humble

```bash
# 设置 locale
sudo apt update && sudo apt install locales
sudo locale-gen en_US en_US.UTF-8
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
export LANG=en_US.UTF-8

# 设置源
sudo apt update && sudo apt install software-properties-common
sudo add-apt-repository universe

# 添加 ROS 2 GPG 密钥
sudo apt update && sudo apt install curl -y
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg

# 添加仓库
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo $UBUNTU_CODENAME) main" | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null

# 安装
sudo apt update
sudo apt install ros-humble-desktop ros-humble-navigation2 ros-humble-nav2-bringup ros-dev-tools
```

#### 1.2 安装 LCM (Ligthweight Communications and Marshalling)

```bash
sudo apt install liblcm-dev python3-lcm

# 如果 apt 不可用，从源码编译
git clone https://github.com/lcm-proj/lcm.git /tmp/lcm
cd /tmp/lcm && mkdir build && cd build
cmake ../..
make -j4
sudo make install
sudo ldconfig
```

#### 1.3 安装 OpenCV

```bash
sudo apt install libopencv-dev python3-opencv
```

### 步骤 2: 编译项目

```bash
# 进入项目目录
cd /path/to/zsibot_roamerx_lite

# Source ROS 2
source /opt/ros/humble/setup.bash

# 编译所有包
colcon build --cmake-args -DFOR_3588=ON -DCMAKE_BUILD_TYPE=Release

# 或者使用项目自带脚本
./build.sh all
```

### 步骤 3: 配置修改

#### 3.1 修改 navigo_params.yaml

```yaml
# 文件路径: src/navigation/src/robot_navigo/params/navigo_params.yaml

# 1. 关闭仿真时间 (所有节点)
use_sim_time: false

# 2. 设置里程计话题
odom_topic: /odom/current_pose

# 3. 设置激光雷达话题
local_costmap:
  local_costmap:
    ros__parameters:
      obstacle_layer:
        scan:
          topic: /laser_scan
          data_type: "LaserScan"

# 4. 设置机器人参数
bt_navigator:
  ros__parameters:
    global_frame: map
    robot_base_frame: base_link
```

#### 3.2 修改 CMakeLists.txt (如果需要)

```bash
# 确保包含了 FOR_3588 定义
cmake -DCMAKE_BUILD_TYPE=Release -DFOR_3588=ON .
```

### 步骤 4: 启动系统

#### 4.1 启动前检查

```bash
# 设置 Jetson 性能
sudo nvpmodel -m 0
sudo jetson_clocks

# Source 环境
source /opt/ros/humble/setup.bash
source install/setup.bash

# 检查硬件话题
ros2 topic list | grep -E "laser|odom|tf"

# 检查 ROS 节点
ros2 node list
```

#### 4.2 启动导航

```bash
# 方式 1: 使用 launch 文件
ros2 launch robot_navigo navigation_bringup.launch.py \
    platform:=XG3588 \
    mc_controller_type:=RL_TRACK_VELOCITY \
    communication_type:=UDP \
    map:=/home/user/maps/your_map.yaml

# 方式 2: 使用 bash 脚本
chmod +x script/bash/start_navigation.sh
./script/bash/start_navigation.sh /path/to/map.yaml

# 方式 3: 使用环境脚本
source nav_env.sh
ros2 launch robot_navigo navigation_bringup.launch.py platform:=XG3588 ...
```

#### 4.3 启动 RViz2 (可视化)

```bash
# 打开 RViz2
rviz2 -d src/navigation/src/robot_navigo/rviz/rviz2_config.rviz
```

### 步骤 5: 发送导航目标

```bash
# 单次导航
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
    "{pose: {header: {frame_id: 'map'}, pose: {position: {x: 2.0, y: 1.0, z: 0.0}, orientation: {w: 1.0}}}}"

# 多目标导航
ros2 action send_goal /navigate_through_poses nav2_msgs/action/NavigateThroughPoses \
    "{poses: [{header: {frame_id: 'map'}, pose: {position: {x: 1.0, y: 0.0, z: 0.0}, orientation: {w: 1.0}}}, {header: {frame_id: 'map'}, pose: {position: {x: 2.0, y: 1.0, z: 0.0}, orientation: {w: 1.0}}}]}"
```

---

## 4. 配置说明

### 4.1 平台参数

| 参数 | 说明 | 可选值 |
|------|------|--------|
| platform | 硬件平台 | XG3588, NX_XG3588, GAZEBO, UE |
| mc_controller_type | 运动控制器 | RL_TRACK_VELOCITY, RL_TRACK_PATH |
| communication_type | 通信类型 | UDP, LCM |

### 4.2 关键话题

| 话题 | 类型 | 说明 |
|------|------|------|
| `/odom/current_pose` | nav_msgs/Odometry | 里程计 (必填) |
| `/laser_scan` | sensor_msgs/LaserScan | 2D 激光雷达 (必填) |
| `/tf` | tf2_msgs/TFMessage | 坐标变换 |
| `/cmd_vel` | geometry_msgs/Twist | 速度指令 (输出) |

### 4.3 性能优化

```bash
# Jetson 性能模式
sudo nvpmodel -m 0  # 最大性能
sudo nvpmodel -m 2  # 平衡模式 (节能)

# 锁定频率
sudo jetson_clocks

# ROS 2 参数
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_DOMAIN_ID=0
```

---

## 5. 常见问题

### Q1: 编译报错找不到头文件

**A:** 确保所有依赖已安装：
```bash
cd /path/to/zsibot_roamerx_lite
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y
```

### Q2: 启动后无反应

**A:** 检查以下几点：
```bash
# 1. 检查 ROS 话题
ros2 topic list

# 2. 检查硬件数据
ros2 topic echo /laser_scan --once
ros2 topic echo /odom/current_pose --once

# 3. 检查 ROS 节点
ros2 node list
ros2 node info /navigo_controller_server

# 4. 检查错误日志
ros2 topic echo /navigo/ea/cmn/intf/nav_error
```

### Q3: 机器人不动

**A:** 检查速度命令：
```bash
# 手动发送速度命令
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist \
    "{linear: {x: 0.2}, angular: {z: 0.0}}" --once

# 监听机器狗命令
ros2 topic echo /highlevel_cmd --once
```

### Q4: 路径规划错误

**A:** 检查地图和定位：
```bash
# 检查地图
ros2 topic echo /map --once

# 检查定位
ros2 topic echo /navigo/ea/cmn/intf/nav_error

# 重新定位 (如果使用 AMCL)
ros2 service call /reinitialize_global_localization std_srvs/srv/Empty
```

### Q5: Jetson 性能不足

**A:** 优化系统性能：
```bash
# 1. 关闭不必要的服务
sudo systemctl stop nvargus-daemon

# 2. 降低 GUI 分辨率
# 在 /boot/extlinux/extlinux.conf 中设置

# 3. 使用 headless 模式
# 在 .bashrc 中添加
export DISPLAY=:0

# 4. 监控性能
tegrastats
```

### Q6: ROS 2 网络问题

**A:** 检查 ROS 2 网络配置：
```bash
# 1. 检查 Domain ID
echo $ROS_DOMAIN_ID

# 2. 使用 Cyclone DDS (推荐)
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

# 3. 配置网络接口
# 在 /etc/environment 中添加
CYCLONEDDS_URI=file:///etc/cyclonedds.xml
```

---

## 附录

### A. 目录结构

```
zsibot_roamerx_lite/
├── src/
│   ├── interface/robots_dog_msgs/     # 消息定义
│   ├── navigation/                    # 导航核心
│   │   └── src/robot_navigo/
│   │       ├── params/navigo_params.yaml
│   │       ├── launch/
│   │       ├── rviz/
│   │       └── src/
│   ├── slam/                          # SLAM 建图
│   └── localization/                  # 定位
├── script/
│   ├── deploy.sh                      # 一键部署脚本
│   ├── bash/                          # Bash 脚本
│   │   ├── check_navigation.sh
│   │   ├── start_navigation.sh
│   │   └── stop_navigation.sh
│   ├── python/                        # Python 脚本
│   │   ├── state_bridge.py
│   │   └── cmd_bridge.py
│   └── dep/                           # 依赖安装脚本
├── map/                               # 地图文件
├── build.sh                           # 编译脚本
└── README.md
```

### B. 常用命令速查

```bash
# 环境设置
source /opt/ros/humble/setup.bash
source install/setup.bash

# 编译
colcon build --cmake-args -DFOR_3588=ON
./build.sh all

# 启动
ros2 launch robot_navigo navigation_bringup.launch.py platform:=XG3588 ...
source nav_env.sh  # 使用环境脚本

# 调试
ros2 topic list
ros2 topic echo /topic_name
ros2 node list
rviz2 -d rviz.rviz

# 导航
ros2 action send_goal /navigate_to_pose ...
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist ...
```

### C. 日志位置

```
/tmp/colcon_build.log          # 编译日志
~/.ros/log/latest/             # ROS 日志
script/logs/                   # 自定义日志
```
