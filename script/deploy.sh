#!/bin/bash
# ============================================================================
# ZsiBot RoamerX Lite 一键部署脚本
# 适用于 Jetson 平台 (Xavier NX / Orin NX / XG3588)
# ============================================================================

set -e

# 颜色定义
RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
BLUE='\033[0;34m'
PURPLE='\033[0;35m'
CYAN='\033[0;36m'
NC='\033[0m'

# 默认配置
ROS_DISTRO="humble"
USE_CUDA=false
CUDA_ARCH="sm_87"  # Xavier NX: sm_87, Orin NX: sm_89, XG3588: sm_80
BUILD_TYPE="Release"
SKIP_DEPENDENCIES=false
SKIP_BUILD=false
SKIP_CONFIG=false

# 显示帮助
show_help() {
    cat << EOF

用法: $0 [选项]

选项:
  --ros-distro DISTRO       ROS 发行版 (默认: humble)
  --cuda-arch ARCH          CUDA 架构 (默认: sm_87)
  --use-cuda                启用 CUDA 加速
  --build-type TYPE         构建类型: Release/Debug (默认: Release)
  --skip-dependencies      跳过依赖安装
  --skip-build             跳过编译
  --skip-config            跳过配置
  --help                    显示此帮助信息

示例:
  $0                       # 完整部署
  $0 --use-cuda            # 启用 CUDA 加速
  $0 --skip-build          # 只做配置不编译
  $0 --cuda-arch sm_89     # Orin NX 架构

EOF
}

# 解析参数
while [[ $# -gt 0 ]]; do
    case $1 in
        --ros-distro)
            ROS_DISTRO="$2"
            shift 2
            ;;
        --cuda-arch)
            CUDA_ARCH="$2"
            shift 2
            ;;
        --use-cuda)
            USE_CUDA=true
            shift
            ;;
        --build-type)
            BUILD_TYPE="$2"
            shift 2
            ;;
        --skip-dependencies)
            SKIP_DEPENDENCIES=true
            shift
            ;;
        --skip-build)
            SKIP_BUILD=true
            shift
            ;;
        --skip-config)
            SKIP_CONFIG=true
            shift
            ;;
        --help)
            show_help
            exit 0
            ;;
        *)
            echo -e "${RED}未知参数: $1${NC}"
            show_help
            exit 1
            ;;
    esac
done

# ============================================================================
# 函数定义
# ============================================================================

print_header() {
    echo ""
    echo -e "${BLUE}============================================================================${NC}"
    echo -e "${BLUE} $1${NC}"
    echo -e "${BLUE}============================================================================${NC}"
}

print_step() {
    echo -e "${CYAN}[*] $1${NC}"
}

print_success() {
    echo -e "${GREEN}[✓] $1${NC}"
}

print_warning() {
    echo -e "${YELLOW}[!] $1${NC}"
}

print_error() {
    echo -e "${RED}[✗] $1${NC}"
}

check_command() {
    if command -v $1 &> /dev/null; then
        return 0
    else
        return 1
    fi
}

# ============================================================================
# 主程序开始
# ============================================================================

echo ""
echo -e "${PURPLE}╔════════════════════════════════════════════════════════════════════════════╗${NC}"
echo -e "${PURPLE}║          ZsiBot RoamerX Lite 导航系统一键部署                               ║${NC}"
echo -e "${PURPLE}╚════════════════════════════════════════════════════════════════════════════╝${NC}"
echo ""

# 获取脚本所在目录
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_DIR="$(dirname "$SCRIPT_DIR")"

# ============================================================================
# 步骤 1: 系统检查
# ============================================================================

print_header "步骤 1/6: 系统检查"

# 检查操作系统
print_step "检查操作系统..."
if [ -f /etc/os-release ]; then
    . /etc/os-release
    echo -e "  操作系统: ${GREEN}${PRETTY_NAME}${NC}"
else
    print_error "无法检测操作系统"
    exit 1
fi

# 检查 Jetson 设备
print_step "检查硬件设备..."
if [ -f /proc/device-tree/model ]; then
    JETSON_MODEL=$(cat /proc/device-tree/model)
    echo -e "  硬件: ${GREEN}${JETSON_MODEL}${NC}"
else
    print_warning "非 Jetson 设备或无法检测"
fi

# 检查 ROS2
print_step "检查 ROS2 环境..."
if [ -f "/opt/ros/${ROS_DISTRO}/setup.bash" ]; then
    print_success "ROS2 ${ROS_DISTRO} 已安装"
else
    print_error "ROS2 ${ROS_DISTRO} 未安装，请先安装"
    echo ""
    echo "安装命令:"
    echo "  sudo apt update"
    echo "  sudo apt install ros-${ROS_DISTRO}-desktop"
    echo "  sudo apt install ros-dev-tools"
    exit 1
fi

# 检查 NVIDIA JetPack (Jetson)
if check_command nvpmodel; then
    print_step "设置 Jetson 性能模式..."
    sudo nvpmodel -m 0 2>/dev/null || true
    sudo jetson_clocks 2>/dev/null || true
    print_success "已设置最大性能模式"
fi

# 设置工作目录
cd "$PROJECT_DIR"
echo -e "  项目目录: ${GREEN}${PROJECT_DIR}${NC}"

# ============================================================================
# 步骤 2: 依赖安装
# ============================================================================

if [ "$SKIP_DEPENDENCIES" = true ]; then
    print_warning "跳过依赖安装 (--skip-dependencies)"
else
    print_header "步骤 2/6: 依赖安装"

    source "/opt/ros/${ROS_DISTRO}/setup.bash"

    print_step "更新软件包列表..."
    sudo apt update -y

    print_step "安装基础开发工具..."
    sudo apt install -y build-essential cmake git python3-colcon-common-extensions python3-rosdep python3-rosinstall python3-rosinstall-generator python3-vcstool

    print_step "安装 ROS2 依赖..."
    # 使用 rosdep 安装依赖
    cd "$PROJECT_DIR"
    if [ -f src ]; then
        # 初始化 rosdep
        if [ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then
            sudo rosdep init
        fi
        rosdep update

        # 安装依赖
        rosdep install --from-paths src --ignore-src -r -y || true
    fi

    print_step "安装 OpenCV..."
    sudo apt install -y libopencv-dev python3-opencv

    print_step "安装 LCM (轻量级通信中间件)..."
    sudo apt install -y liblcm-dev python3-lcm || {
        # 如果 apt 安装失败，尝试源码安装
        git clone https://github.com/lcm-proj/lcm.git /tmp/lcm
        cd /tmp/lcm && mkdir build && cd build
        cmake .. && make -j4 && sudo make install
        sudo ldconfig
        cd "$PROJECT_DIR"
    }

    if [ "$USE_CUDA" = true ]; then
        print_step "安装 CUDA 依赖..."
        sudo apt install -y libcuda-dev
        # 检查 CUDA 版本
        if check_command nvcc; then
            CUDA_VERSION=$(nvcc --version | tail -1 | awk '{print $5}' | sed 's/,//')
            echo -e "  CUDA 版本: ${GREEN}${CUDA_VERSION}${NC}"
        fi
        echo -e "  CUDA 架构: ${GREEN}${CUDA_ARCH}${NC}"
    fi

    print_success "依赖安装完成"
fi

# ============================================================================
# 步骤 3: 编译项目
# ============================================================================

if [ "$SKIP_BUILD" = true ]; then
    print_warning "跳过编译 (--skip-build)"
else
    print_header "步骤 3/6: 编译项目"

    source "/opt/ros/${ROS_DISTRO}/setup.bash"

    # 清理旧的构建 (可选)
    if [ -d "$PROJECT_DIR/build" ] && [ "$FORCE_CLEAN" = true ]; then
        print_step "清理旧构建..."
        rm -rf build install log
    fi

    print_step "开始编译..."
    cd "$PROJECT_DIR"

    # 编译参数
    CMAKE_ARGS=""
    CMAKE_ARGS+=" -DCMAKE_BUILD_TYPE=${BUILD_TYPE}"
    CMAKE_ARGS+=" -DCMAKE_EXPORT_COMPILE_COMMANDS=ON"
    CMAKE_ARGS+=" -DFOR_3588=ON"

    if [ "$USE_CUDA" = true ]; then
        CMAKE_ARGS+=" -DCMAKE_CUDA_ARCHITECTURES=${CUDA_ARCH}"
    fi

    echo -e "  编译参数: ${CYAN}${CMAKE_ARGS}${NC}"

    # 执行编译
    colcon build \
        --cmake-args ${CMAKE_ARGS} \
        --parallel-workers $(nproc) \
        2>&1 | tee /tmp/colcon_build.log || {
        print_error "编译失败！日志保存在 /tmp/colcon_build.log"
        exit 1
    }

    print_success "编译完成"

    # Source 编译产物
    source "$PROJECT_DIR/install/setup.bash"
fi

# ============================================================================
# 步骤 4: 配置检查和优化
# ============================================================================

if [ "$SKIP_CONFIG" = true ]; then
    print_warning "跳过配置 (--skip-config)"
else
    print_header "步骤 4/6: 配置检查和优化"

    source "/opt/ros/${ROS_DISTRO}/setup.bash"
    source "$PROJECT_DIR/install/setup.bash"

    # 检查关键配置文件
    print_step "检查配置文件..."

    CONFIG_FILE="$PROJECT_DIR/src/navigation/src/robot_navigo/params/navigo_params.yaml"
    if [ -f "$CONFIG_FILE" ]; then
        # 检查 use_sim_time
        if grep -q "use_sim_time: False" "$CONFIG_FILE"; then
            print_success "navigo_params.yaml: use_sim_time 已设置为 False"
        elif grep -q "use_sim_time: True" "$CONFIG_FILE"; then
            print_warning "navigo_params.yaml: use_sim_time 仍为 True，正在修改..."
            sed -i 's/use_sim_time: True/use_sim_time: False/g' "$CONFIG_FILE"
            print_success "已修改 use_sim_time 为 False"
        fi

        # 检查 odom_topic
        if grep -q "odom_topic: /odom/current_pose" "$CONFIG_FILE"; then
            print_success "navigo_params.yaml: odom_topic 已设置为 /odom/current_pose"
        else
            print_warning "odom_topic 可能未正确配置，请手动检查"
        fi
    else
        print_error "找不到配置文件: $CONFIG_FILE"
    fi

    # 创建环境变量脚本
    print_step "创建环境变量脚本..."

    ENV_SCRIPT="$PROJECT_DIR/nav_env.sh"
    cat > "$ENV_SCRIPT" << 'EOF'
#!/bin/bash
# ZsiBot RoamerX Lite 环境变量配置

# ROS2 基础环境
source /opt/ros/humble/setup.bash

# 项目环境
source $(dirname "$0")/install/setup.bash

# ROS2 网络配置
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}
export RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}

# CUDA 配置 (如果启用)
# export CUDA_VISIBLE_DEVICES=0

# Jetson 性能模式提示
echo "⚠️  如果是 Jetson 设备，请运行: sudo nvpmodel -m 0 && sudo jetson_clocks"
echo ""
echo "✅ 环境已加载，可以开始工作了！"
echo "   - 启动导航: ros2 launch robot_navigo navigation_bringup.launch.py platform:=XG3588 mc_controller_type:=RL_TRACK_VELOCITY communication_type:=UDP map:=/path/to/map.yaml"
echo "   - 检查话题: ros2 topic list"
echo "   - 发送目标: ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose '{pose: {header: {frame_id: '\''map'\''}, pose: {position: {x: 1.0, y: 1.0, z: 0.0}, orientation: {w: 1.0}}}}'"
EOF

    chmod +x "$ENV_SCRIPT"
    print_success "环境脚本已创建: nav_env.sh"

    # 创建系统服务 (可选)
    print_step "提示: 如需开机自启，可以创建 systemd 服务"
fi

# ============================================================================
# 步骤 5: 验证安装
# ============================================================================

print_header "步骤 5/6: 验证安装"

source "/opt/ros/${ROS_DISTRO}/setup.bash"
source "$PROJECT_DIR/install/setup.bash"

print_step "检查编译产物..."

# 检查关键节点
KEY_NODES=(
    "hardware_bridge_node"
    "odom_to_tf_broadcaster"
    "mode_status_pub"
    "vel_cmd_udp_pub"
)

ALL_OK=true
for node in "${KEY_NODES[@]}"; do
    if [ -f "$PROJECT_DIR/install/robot_navigo/lib/robot_navigo/$node" ]; then
        print_success "$node 已编译"
    else
        print_error "$node 未找到"
        ALL_OK=false
    fi
done

# 检查消息类型
print_step "检查消息类型..."
if [ -d "$PROJECT_DIR/install/robots_dog_msgs" ]; then
    print_success "robots_dog_msgs 已编译"
else
    print_error "robots_dog_msgs 未找到"
    ALL_OK=false
fi

# 尝试运行简单命令
print_step "运行简单测试..."
if ros2 pkg prefix robot_navigo &> /dev/null; then
    print_success "robot_navigo 包可访问"
else
    print_error "robot_navigo 包不可访问"
    ALL_OK=false
fi

# ============================================================================
# 步骤 6: 完成信息
# ============================================================================

print_header "步骤 6/6: 部署完成"

echo ""
if [ "$ALL_OK" = true ]; then
    echo -e "${GREEN}╔════════════════════════════════════════════════════════════════════════════╗${NC}"
    echo -e "${GREEN}║                              部署成功！                                     ║${NC}"
    echo -e "${GREEN}╚════════════════════════════════════════════════════════════════════════════╝${NC}"
    echo ""
    echo -e "${CYAN}快速开始:${NC}"
    echo ""
    echo "  # 1. 设置环境变量"
    echo "  ${YELLOW}source nav_env.sh${NC}"
    echo ""
    echo "  # 2. 设置 Jetson 性能 (如适用)"
    echo "  ${YELLOW}sudo nvpmodel -m 0 && sudo jetson_clocks${NC}"
    echo ""
    echo "  # 3. 检查硬件话题"
    echo "  ${YELLOW}ros2 topic list | grep -E 'laser|odom|tf'${NC}"
    echo ""
    echo "  # 4. 启动导航"
    echo "  ${YELLOW}ros2 launch robot_navigo navigation_bringup.launch.py \${NC}"
    echo "      ${YELLOW}platform:=XG3588 \${NC}"
    echo "      ${YELLOW}mc_controller_type:=RL_TRACK_VELOCITY \${NC}"
    echo "      ${YELLOW}communication_type:=UDP \${NC}"
    echo "      ${YELLOW}map:=/path/to/your/map.yaml${NC}"
    echo ""
    echo "  # 5. 发送导航目标"
    echo "  ${YELLOW}ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \${NC}"
    echo "      ${YELLOW}'{pose: {header: {frame_id: \"map\"}, pose: {position: {x: 1.0, y: 1.0, z: 0.0}, orientation: {w: 1.0}}}}'${NC}"
    echo ""
    echo -e "${CYAN}帮助命令:${NC}"
    echo ""
    echo "  ${YELLOW}bash script/bash/check_navigation.sh${NC}    - 检查话题状态"
    echo "  ${YELLOW}rosw2 node list | grep navigo${NC}           - 查看导航节点"
    echo "  ${YELLOW}rosw2 topic echo /navigo/ea/cmn/intf/nav_error${NC} - 查看错误"
    echo ""
else
    echo -e "${RED}╔════════════════════════════════════════════════════════════════════════════╗${NC}"
    echo -e "${RED}║                              部署失败！                                     ║${NC}"
    echo -e "${RED}╚════════════════════════════════════════════════════════════════════════════╝${NC}"
    echo ""
    print_warning "请检查上述错误信息并修复后重试"
fi

echo ""
echo -e "${BLUE}============================================================================${NC}"
echo -e "${BLUE} 日志文件: /tmp/colcon_build.log${NC}"
echo -e "${BLUE} 项目目录: ${PROJECT_DIR}${NC}"
echo -e "${BLUE}============================================================================${NC}"
echo ""
