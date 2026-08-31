#!/usr/bin/env bash
# ============================================================
# 一键停止脚本 - 终止所有导航相关进程
# ============================================================

set -e

RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
CYAN='\033[0;36m'
NC='\033[0m'

log_info()  { echo -e "${GREEN}[INFO]${NC} $*"; }
log_warn()  { echo -e "${YELLOW}[WARN]${NC} $*"; }

echo -e "${CYAN}==== 终止所有导航相关进程 ====${NC}"

log_info "优雅终止中..."
pkill -f "localization.launch.py" 2>/dev/null || true
pkill -f "navigation_bringup.launch.py" 2>/dev/null || true
pkill -f "rviz2" 2>/dev/null || true
pkill -f "cmd_vel_bridge.py" 2>/dev/null || true
pkill -f "component_container_isolated" 2>/dev/null || true
pkill -f "vel_cmd_udp_pub" 2>/dev/null || true
pkill -f "mode_status_pub" 2>/dev/null || true
sleep 2

log_info "清理残留进程..."
pkill -9 -f "localization.launch.py" 2>/dev/null || true
pkill -9 -f "navigation_bringup.launch.py" 2>/dev/null || true
pkill -9 -f "rviz2" 2>/dev/null || true
pkill -9 -f "cmd_vel_bridge.py" 2>/dev/null || true
pkill -9 -f "component_container_isolated" 2>/dev/null || true
pkill -9 -f "vel_cmd_udp_pub" 2>/dev/null || true
pkill -9 -f "mode_status_pub" 2>/dev/null || true

if [ -f "/opt/ros/humble/setup.bash" ]; then
    source /opt/ros/humble/setup.bash 2>/dev/null
    ros2 daemon stop 2>/dev/null || true
fi

sleep 1

REMAINING=$(ps -eo pid,cmd | grep -E "localization.launch|navigation_bringup|rviz2|cmd_vel_bridge|component_container_isolated" | grep -v grep || true)
if [ -z "${REMAINING}" ]; then
    log_info "所有进程已清理完毕 ✓"
else
    log_warn "仍有残留进程:"
    echo "${REMAINING}"
fi

echo -e "${CYAN}==== 完成 ====${NC}"
