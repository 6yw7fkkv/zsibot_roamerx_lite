#!/usr/bin/env bash
# ============================================================
# 真机测试一键启动脚本（极速版 - 仅等待3秒）
# 流程：启动定位 → 等待3秒 → 加载地图 → 启动导航 → RViz → 桥接
# ============================================================

set -e

# ---- 参数解析 ----
ENABLE_BRIDGE=true
PLATFORM="NX_XG3588"
MAP_FILE=""
PCD_FILE=""

while [[ $# -gt 0 ]]; do
    case "$1" in
        --no-bridge) ENABLE_BRIDGE=false; shift ;;
        --platform) PLATFORM="$2"; shift 2 ;;
        --map) MAP_FILE="$2"; shift 2 ;;
        --pcd) PCD_FILE="$2"; shift 2 ;;
        --help|-h)
            echo "真机测试一键启动脚本（极速版）"
            echo "用法: bash start_all.sh [--no-bridge] [--platform NX_XG3588] [--map /path/map.yaml] [--pcd /path/map.pcd]"
            exit 0 ;;
        *) echo "未知参数: $1"; exit 1 ;;
    esac
done

# ---- 工作空间检测 ----
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
find_workspace() {
    local d="$1"
    [ -f "$d/install/setup.bash" ] && echo "$d" && return 0
    [[ "$d" == */install/* ]] && d="$(dirname "$(dirname "$(dirname "$d")")")" && [ -f "$d/install/setup.bash" ] && echo "$d" && return 0
    [[ "$d" == */src/* ]] && d="$(dirname "$(dirname "$d")")" && [ -f "$d/install/setup.bash" ] && echo "$d" && return 0
    return 1
}
WORKSPACE_DIR=""
if find_workspace "$(pwd)"; then WORKSPACE_DIR="$(find_workspace "$(pwd)")"; else WORKSPACE_DIR="$(dirname "$(dirname "$SCRIPT_DIR")")"; fi
if [ ! -f "$WORKSPACE_DIR/install/setup.bash" ]; then echo "错误: 找不到工作空间"; exit 1; fi

# ---- 默认配置 ----
PLATFORM="${PLATFORM:-NX_XG3588}"
MC_CONTROLLER_TYPE="RL_TRACK_VELOCITY"
COMMUNICATION_TYPE="UDP"
TF_TYPE="localization_tf"

[ -z "$MAP_FILE" ] && MAP_FILE="${WORKSPACE_DIR}/map/map.yaml"
[ -z "$PCD_FILE" ] && PCD_FILE="$HOME/.jszr/map/map.pcd"

RVIZ_CONFIG="${WORKSPACE_DIR}/src/navigation/src/robot_navigo/rviz/rviz2_config.rviz"
BRIDGE_EXEC_DIR="/home/robot/zsibot_roamerx_lite-main/zsibot_roamerx_lite-main/src/genisom_L1_sdk-main/example/build"
BRIDGE_EXEC="./cmd_vel_bridge"

# ---- 日志 ----
LOG_DIR="$HOME/.ros"; mkdir -p "$LOG_DIR"
TIMESTAMP=$(date +"%Y-%m-%d-%H-%M-%S")
LOG_FILE="$LOG_DIR/${TIMESTAMP}_start_all.log"
exec 1> >(tee -a "$LOG_FILE") 2> >(tee -a "$LOG_FILE" >&2)

RED='\033[0;31m'; GREEN='\033[0;32m'; YELLOW='\033[1;33m'; CYAN='\033[0;36m'; NC='\033[0m'
log_info() { echo -e "${GREEN}[INFO]${NC} $*"; }
log_warn() { echo -e "${YELLOW}[WARN]${NC} $*"; }
log_error() { echo -e "${RED}[ERROR]${NC} $*"; }
log_step() { echo -e "\n${CYAN}==== $* ====${NC}"; }

# ---- 环境 ----
source /opt/ros/humble/setup.bash
source "$WORKSPACE_DIR/install/setup.bash"

cleanup() {
    log_step "清理中..."
    pkill -f "localization.launch.py" || true
    pkill -f "navigation_bringup.launch.py" || true
    pkill -f "rviz2" || true
    pkill -f "pointcloud_to_laserscan_node" || true
    pkill -f "static_transform_publisher" || true
    pkill -f "cmd_vel_bridge" || true
    sleep 1
    pkill -9 -f "localization.launch.py" || true
    pkill -9 -f "navigation_bringup.launch.py" || true
    pkill -9 -f "rviz2" || true
    pkill -9 -f "pointcloud_to_laserscan_node" || true
    pkill -9 -f "static_transform_publisher" || true
    pkill -9 -f "cmd_vel_bridge" || true
    ros2 daemon stop 2>/dev/null || true
    log_info "清理完成"; exit 0
}
trap cleanup SIGINT SIGTERM

# ---- 清理残留 ----
log_info "清理残留进程..."
pkill -f "localization.launch.py" 2>/dev/null || true
pkill -f "navigation_bringup.launch.py" 2>/dev/null || true
pkill -f "rviz2" 2>/dev/null || true
pkill -f "pointcloud_to_laserscan_node" 2>/dev/null || true
pkill -f "static_transform_publisher" 2>/dev/null || true
pkill -f "cmd_vel_bridge" 2>/dev/null || true
sleep 1

# ============================================================
# 步骤 1: 启动定位节点
# ============================================================
log_step "步骤 1: 启动定位节点"
cd "$WORKSPACE_DIR"
ros2 launch localization localization.launch.py &
LOC_PID=$!
log_info "定位节点已启动 (PID: $LOC_PID)"

# ---- 等待定位主题出现（确保节点已启动） ----
log_info "等待 localization_info 主题..."
MAX_WAIT=30
WAIT_COUNT=0
while [ $WAIT_COUNT -lt $MAX_WAIT ]; do
    if ros2 topic list 2>/dev/null | grep -q "localization_info"; then
        log_info "主题已出现，定位节点已就绪"
        break
    fi
    sleep 1
    WAIT_COUNT=$((WAIT_COUNT+1))
done
if [ $WAIT_COUNT -ge $MAX_WAIT ]; then
    log_error "定位主题超时，退出"
    cleanup
fi

# ============================================================
# 步骤 2: 固定等待 3 秒（极速模式）
# ============================================================
log_step "步骤 2: 等待 3 秒让定位节点初步运行"
for ((i=1; i<=3; i++)); do
    printf "\r等待 %d/3 秒..." $i
    sleep 1
done
echo ""
log_info "3 秒等待结束，继续启动后续节点（定位可能尚未完全收敛）"

# ============================================================
# 步骤 3: 加载 PCD 地图
# ============================================================
log_step "步骤 3: 加载 PCD 地图"
if [ -f "$PCD_FILE" ]; then
    ros2 service call /load_map_service robots_dog_msgs/srv/LoadMap "{pcd_path: $PCD_FILE}" || log_warn "地图加载服务调用失败"
    log_info "PCD 地图加载请求已发送: $PCD_FILE"
else
    log_error "PCD 地图文件不存在: $PCD_FILE，无法继续"
    cleanup
fi
sleep 2

# ============================================================
# 步骤 4: 启动导航（含点云转激光扫描）
# ============================================================
log_step "步骤 4: 启动导航栈"
# 点云转激光扫描（可选）
if ros2 topic list 2>/dev/null | grep -q "/front_lidar"; then
    log_info "启动点云转激光扫描"
    ros2 run tf2_ros static_transform_publisher 0 0 0 0 0 0 map livox_frame &
    ros2 run pointcloud_to_laserscan pointcloud_to_laserscan_node \
        --ros-args -p target_frame:=map -p min_height:=-0.3 -p max_height:=0.3 \
        -p angle_min:=-3.14159 -p angle_max:=3.14159 -p angle_increment:=0.01745 \
        -p scan_time:=0.1 -p range_min:=0.1 -p range_max:=20.0 -p use_inf:=true \
        -r cloud_in:=/front_lidar -r scan:=/laser_scan &
    sleep 2
fi

# 注入地图路径
PARAMS_FILE="${WORKSPACE_DIR}/install/robot_navigo/share/robot_navigo/params/navigo_params.yaml"
[ -f "$PARAMS_FILE" ] && sed -i "s|yaml_filename:.*|yaml_filename: \"$MAP_FILE\"|" "$PARAMS_FILE"

# 启动导航
ros2 launch robot_navigo navigation_bringup.launch.py \
    platform:="$PLATFORM" mc_controller_type:="$MC_CONTROLLER_TYPE" \
    communication_type:="$COMMUNICATION_TYPE" tf_type:="$TF_TYPE" map:="$MAP_FILE" &
NAV_PID=$!
log_info "导航已启动 (PID: $NAV_PID)"
sleep 5

# ============================================================
# 步骤 5: 启动 RViz（错峰）
# ============================================================
log_step "步骤 5: 启动 RViz2"
rviz2 -d "$RVIZ_CONFIG" &
RVIZ_PID=$!
log_info "RViz2 已启动 (PID: $RVIZ_PID)"
sleep 2

# ============================================================
# 步骤 6: 启动 cmd_vel 桥接（底盘驱动，最后）
# ============================================================
BRIDGE_PID=""
if [ "$ENABLE_BRIDGE" = true ]; then
    log_step "步骤 6: 启动 cmd_vel 桥接"
    if [ -d "$BRIDGE_EXEC_DIR" ] && [ -x "$BRIDGE_EXEC_DIR/$BRIDGE_EXEC" ]; then
        (cd "$BRIDGE_EXEC_DIR" && source /opt/ros/humble/setup.bash && exec ./cmd_vel_bridge) &
        BRIDGE_PID=$!
        log_info "桥接已启动 (PID: $BRIDGE_PID)"
    else
        log_error "桥接程序不存在: $BRIDGE_EXEC_DIR/$BRIDGE_EXEC"
    fi
else
    log_step "跳过桥接 (--no-bridge)"
fi

# ============================================================
# 完成
# ============================================================
log_step "全部启动完成！"
echo ""
log_info "定位节点:   PID $LOC_PID"
log_info "导航栈:     PID $NAV_PID"
[ -n "$BRIDGE_PID" ] && log_info "cmd_vel桥接: PID $BRIDGE_PID"
log_info "RViz2:      PID $RVIZ_PID"
log_warn "按 Ctrl+C 停止所有进程"
wait