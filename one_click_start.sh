#!/bin/bash
# one_click_start.sh - 一键启动（含环境加载和服务等待）

# 在脚本内部先加载 ROS 环境（确保本脚本自身可用）
if [ -f /opt/ros/humble/setup.bash ]; then
    source /opt/ros/humble/setup.bash
fi
# 如果有工作空间，取消注释并修改路径
# if [ -f ~/ros2_ws/install/setup.bash ]; then
#     source ~/ros2_ws/install/setup.bash
# fi

set -e

SCRIPT_DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" && pwd )"
cd "$SCRIPT_DIR"

LOG_FILE="/tmp/zsibot_localization.log"
> "$LOG_FILE"

echo "【1/5】启动定位节点 (后台运行)..."
bash src/localization/run_localization.sh > "$LOG_FILE" 2>&1 &
LOCAL_PID=$!

echo "【2/5】等待定位节点就绪 (检测 'Sensor Status')..."
while ! grep -q "Sensor Status" "$LOG_FILE"; do
    sleep 1
done
echo "检测到 Sensor Status，定位已就绪。"

echo "【3/5】等待地图加载服务可用..."
TIMEOUT=30
ELAPSED=0
while ! ros2 service list 2>/dev/null | grep -q "/load_map_service"; do
    if [ $ELAPSED -ge $TIMEOUT ]; then
        echo "错误：等待超时，/load_map_service 服务未出现。"
        kill $LOCAL_PID 2>/dev/null
        exit 1
    fi
    sleep 1
    ELAPSED=$((ELAPSED+1))
done
echo "服务已就绪。"

echo "【4/5】加载地图..."
if [ ! -f "$HOME/.jszr/map/map.pcd" ]; then
    echo "错误：地图文件不存在！"
    kill $LOCAL_PID 2>/dev/null
    exit 1
fi

MAX_RETRIES=3
for i in $(seq 1 $MAX_RETRIES); do
    if ros2 service call /load_map_service robots_dogs_msgs/srv/LoadMap \
        "{pcd_path: $HOME/.jszr/map/map.pcd}" > /dev/null 2>&1; then
        echo "地图加载成功。"
        break
    else
        echo "地图加载失败 ($i/$MAX_RETRIES)，重试..."
        sleep 2
    fi
    if [ $i -eq $MAX_RETRIES ]; then
        echo "警告：地图加载最终失败，导航可能无法工作。"
    fi
done

echo "【5/5】启动导航和RViz终端（已加载 ROS 环境）..."
# 注意：此处显式 source 环境，确保子终端可用
gnome-terminal -- bash -c "source /opt/ros/humble/setup.bash; cd '$SCRIPT_DIR' && bash script/bash/start_navigation.sh nav; exec bash" &
gnome-terminal -- bash -c "source /opt/ros/humble/setup.bash; cd '$SCRIPT_DIR' && bash script/bash/start_navigation.sh rviz; exec bash" &

echo "所有服务已启动。"
echo "按 Ctrl+C 停止定位节点并退出脚本。"

trap 'echo "停止定位节点..."; kill $LOCAL_PID 2>/dev/null; exit' INT TERM

wait $LOCAL_PID
