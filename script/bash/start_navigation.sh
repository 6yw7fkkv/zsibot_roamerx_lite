#! /bin/bash
# ============================================================
# 启动 ROS2 Navigation Stack 与 RViz2 可视化
# 使用相对路径加载地图与 RViz 配置
# 整合点云转激光扫描 ( /front_lidar -> /laser_scan in map frame )
# ============================================================

# 当前脚本所在目录
SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"

# 项目根目录（上上级：script/bash -> script -> 项目根目录）
PROJECT_DIR="$(cd "${SCRIPT_DIR}/../.." && pwd)"

# ROS2 工作空间路径
WORKSPACE_DIR="${PROJECT_DIR}"

# 地图与RViz配置文件路径
MAP_PATH="/home/robot/.jszr/map/map.yaml"
RVIZ_CONFIG="${PROJECT_DIR}/src/navigation/src/robot_navigo/rviz/rviz2_config.rviz"

on_interrupt() {
  echo "[INFO] Caught interrupt, stopping child processes..."
  pkill -P $$ >/dev/null 2>&1 || true
  exit 130
}

trap on_interrupt INT TERM

# 检查 setup.bash 是否存在
if [ ! -f "${WORKSPACE_DIR}/install/setup.bash" ]; then
  echo "【ERROR】找不到 ${WORKSPACE_DIR}/install/setup.bash"
  echo "请先执行: colcon build"
  exit 1
fi

print_usage() {
  echo "Usage: $0 {nav|rviz|all|print}"
  echo "  nav   : 启动导航栈（当前终端前台运行）并自动启动点云转激光扫描"
  echo "  rviz  : 启动 RViz2（当前终端前台运行）"
  echo "  all   : 有 gnome-terminal 时自动开两个终端（nav+rviz）；MATRiX 仿真需单独启动"
  echo "  print : 打印 UE 推荐的三终端命令（sim+nav+rviz）"
}

start_nav() {
  source "${WORKSPACE_DIR}/install/setup.bash"

  # ---------- 启动点云转激光扫描（后台） ----------
  # 检查 /front_lidar 话题是否存在
  if ros2 topic list 2>/dev/null | grep -q "/front_lidar"; then
    echo "发现 /front_lidar 话题，启动点云转激光扫描节点 (输出 /laser_scan in map frame) ..."

    # 1. 发布静态 TF (map -> livox_frame)，若系统已有该 TF 可忽略此行
    # 如果您的 TF 树已包含 map 到 livox_frame 的变换，可注释掉下面这行
    ros2 run tf2_ros static_transform_publisher 0 0 0 0 0 0 map livox_frame &

    # 2. 启动转换节点
    ros2 run pointcloud_to_laserscan pointcloud_to_laserscan_node \
      --ros-args \
      -p target_frame:=map \
      -p min_height:=-0.3 \
      -p max_height:=0.3 \
      -p angle_min:=-3.14159 \
      -p angle_max:=3.14159 \
      -p angle_increment:=0.01745 \
      -p scan_time:=0.1 \
      -p range_min:=0.1 \
      -p range_max:=20.0 \
      -p use_inf:=true \
      -r cloud_in:=/front_lidar \
      -r scan:=/laser_scan &

    # 等待节点启动完成
    sleep 2
    echo "点云转换节点已启动 (后台运行)"
  else
    echo "⚠️ 警告: /front_lidar 话题不存在，跳过激光转换。导航将无法获取激光数据。"
  fi

  # ---------- 原有导航启动逻辑 ----------
  # 直接注入地图路径到 params 文件，绕过 launch 参数传递问题
  PARAMS_FILE="${WORKSPACE_DIR}/install/robot_navigo/share/robot_navigo/params/navigo_params.yaml"
  if [ -f "${PARAMS_FILE}" ]; then
    sed -i "s|yaml_filename:.*|yaml_filename: \"${MAP_PATH}\"|" "${PARAMS_FILE}"
    echo "地图路径已注入: ${MAP_PATH}"
  fi

  exec ros2 launch robot_navigo navigation_bringup.launch.py \
    platform:=NX_XG3588 \
    mc_controller_type:=RL_TRACK_VELOCITY \
    communication_type:=UDP \
    map:="${MAP_PATH}" \
    use_sim_time:=false \
    enable_hardware_bridge:=true \
    use_composition:=False \
    autostart:=true
}

start_rviz() {
  source "${WORKSPACE_DIR}/install/setup.bash"
  exec rviz2 -d "${RVIZ_CONFIG}"
}

print_split_commands() {
  echo "# 终端0：启动 MATRiX 仿真（提供 odom）"
  echo "cd ../matrix && bash run_sim.sh 1 3"
  echo
  echo "# 终端1：启动导航栈（含激光转换）"
  echo "bash script/bash/start_navigation.sh nav"
  echo
  echo "# 终端2：启动 RViz2"
  echo "bash script/bash/start_navigation.sh rviz"
}

if [ $# -lt 1 ]; then
  print_usage
  exit 1
fi

case "$1" in
  nav)
    echo ">>> Launching Navigation Stack (with lidar conversion)..."
    start_nav
    ;;
  rviz)
    echo ">>> Launching RViz2..."
    start_rviz
    ;;
  print)
    print_split_commands
    ;;
  all)
    if command -v gnome-terminal >/dev/null 2>&1; then
      gnome-terminal -- bash -c "cd '${PROJECT_DIR}' && bash script/bash/start_navigation.sh nav; exec bash"
      gnome-terminal -- bash -c "cd '${PROJECT_DIR}' && bash script/bash/start_navigation.sh rviz; exec bash"
    else
      echo "[INFO] gnome-terminal not found. 请手动在两个终端分别执行："
      print_split_commands
    fi
    ;;
  *)
    print_usage
    exit 1
    ;;
esac



##! /bin/bash
## ============================================================
## 启动 ROS2 Navigation Stack 与 RViz2 可视化
## 使用相对路径加载地图与 RViz 配置
## ============================================================
#
## 当前脚本所在目录
#SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
#
## 项目根目录（上上级：script/bash -> script -> 项目根目录）
#PROJECT_DIR="$(cd "${SCRIPT_DIR}/../.." && pwd)"
#
## ROS2 工作空间路径
#WORKSPACE_DIR="${PROJECT_DIR}"
#
## 地图与RViz配置文件路径
#MAP_PATH="${PROJECT_DIR}/map/map.yaml"
#RVIZ_CONFIG="${PROJECT_DIR}/src/navigation/src/robot_navigo/rviz/rviz2_config.rviz"
#
#on_interrupt() {
#  echo "[INFO] Caught interrupt, stopping child processes..."
#  pkill -P $$ >/dev/null 2>&1 || true
#  exit 130
#}
#
#trap on_interrupt INT TERM
#
## 检查 setup.bash 是否存在
#if [ ! -f "${WORKSPACE_DIR}/install/setup.bash" ]; then
#  echo "【ERROR】找不到 ${WORKSPACE_DIR}/install/setup.bash"
#  echo "请先执行: colcon build"
#  exit 1
#fi
#
#print_usage() {
#  echo "Usage: $0 {nav|rviz|all|print}"
#  echo "  nav   : 启动导航栈（当前终端前台运行）"
#  echo "  rviz  : 启动 RViz2（当前终端前台运行）"
#  echo "  all   : 有 gnome-terminal 时自动开两个终端（nav+rviz）；MATRiX 仿真需单独启动"
#  echo "  print : 打印 UE 推荐的三终端命令（sim+nav+rviz）"
#}
#
#start_nav() {
#  source "${WORKSPACE_DIR}/install/setup.bash"
#
#  # 直接注入地图路径到 params 文件，绕过 launch 参数传递问题
#  PARAMS_FILE="${WORKSPACE_DIR}/install/robot_navigo/share/robot_navigo/params/navigo_params.yaml"
#  if [ -f "${PARAMS_FILE}" ]; then
#    sed -i "s|yaml_filename:.*|yaml_filename: \"${MAP_PATH}\"|" "${PARAMS_FILE}"
#    echo "地图路径已注入: ${MAP_PATH}"
#  fi
#
#  exec ros2 launch robot_navigo navigation_bringup.launch.py \
#    platform:=NX_XG3588 \
#    mc_controller_type:=RL_TRACK_VELOCITY \
#    communication_type:=UDP \
#    map:="${MAP_PATH}" \
#    use_sim_time:=false \
#    enable_hardware_bridge:=true \
#    use_composition:=False \
#    autostart:=true
#}
#
#start_rviz() {
#  source "${WORKSPACE_DIR}/install/setup.bash"
#  exec rviz2 -d "${RVIZ_CONFIG}"
#}
#
#print_split_commands() {
#  echo "# 终端0：启动 MATRiX 仿真（提供 odom）"
#  echo "cd ../matrix && bash run_sim.sh 1 3"
#  echo
#  echo "# 终端1：启动导航栈"
#  echo "bash script/bash/start_navigation.sh nav"
#  echo
#  echo "# 终端2：启动 RViz2"
#  echo "bash script/bash/start_navigation.sh rviz"
#}
#
#if [ $# -lt 1 ]; then
#  print_usage
#  exit 1
#fi
#
#case "$1" in
#  nav)
#    echo ">>> Launching Navigation Stack..."
#    start_nav
#    ;;
#  rviz)
#    echo ">>> Launching RViz2..."
#    start_rviz
#    ;;
#  print)
#    print_split_commands
#    ;;
#  all)
#    if command -v gnome-terminal >/dev/null 2>&1; then
#      gnome-terminal -- bash -c "cd '${PROJECT_DIR}' && bash script/bash/start_navigation.sh nav; exec bash"
#      gnome-terminal -- bash -c "cd '${PROJECT_DIR}' && bash script/bash/start_navigation.sh rviz; exec bash"
#    else
#      echo "[INFO] gnome-terminal not found. 请手动在两个终端分别执行："
#      print_split_commands
#    fi
#    ;;
#  *)
#    print_usage
#    exit 1
#    ;;
#esac