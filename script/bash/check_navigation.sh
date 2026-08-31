#!/bin/bash
# ============================================================
# Navigo 验证和诊断脚本
# 检查当前话题状态并确认配置是否正确
# ============================================================

# 颜色定义
RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
BLUE='\033[0;34m'
NC='\033[0m'

echo -e "${BLUE}========================================================${NC}"
echo -e "${BLUE}  Navigo 验证和诊断脚本${NC}"
echo -e "${BLUE}========================================================${NC}"

# 步骤 1: 检查 ROS2 环境
echo ""
echo -e "${GREEN}[1/6] 检查 ROS2 环境...${NC}"
if [ -f "/opt/ros/humble/setup.bash" ]; then
    source /opt/ros/humble/setup.bash
    echo -e "  ${GREEN}✓${NC} ROS2 Humble 已加载"
else
    echo -e "  ${RED}✗${NC} 未找到 ROS2 Humble"
    exit 1
fi

# 步骤 2: 列出所有话题
echo ""
echo -e "${GREEN}[2/6] 列出所有话题...${NC}"
ALL_TOPICS=$(ros2 topic list 2>/dev/null)
if [ -z "$ALL_TOPICS" ]; then
    echo -e "  ${RED}✗${NC} 没有发现任何话题，ROS2 可能未运行"
    exit 1
else
    echo -e "  ${GREEN}✓${NC} 发现 $(echo "$ALL_TOPICS" | wc -l) 个话题"
fi

# 步骤 3: 检查关键话题
echo ""
echo -e "${GREEN}[3/6] 检查关键话题...${NC}"

# 需要检查的话题列表
REQUIRED_TOPICS=(
    "/odom/current_pose"
    "/tf"
    "/tf_static"
    "/laser_scan"
    "/highlevel_cmd"
    "/highlevel_robotstate"
    "/cmd_vel"
    "/navigo/bs/cmn/intf/odom_raw"
)

for topic in "${REQUIRED_TOPICS[@]}"; do
    if echo "$ALL_TOPICS" | grep -q "^${topic}$"; then
        # 获取话题类型
        TOPIC_TYPE=$(ros2 topic info "$topic" 2>/dev/null | grep "Type:" | awk '{print $2}')
        echo -e "  ${GREEN}✓${NC} ${topic} [${TOPIC_TYPE}]"
    else
        echo -e "  ${YELLOW}⚠${NC} ${topic} 未找到"
    fi
done

# 步骤 4: 检查 navigo 节点
echo ""
echo -e "${GREEN}[4/6] 检查 Navigo 节点...${NC}"
NAVIGO_NODES=$(ros2 node list 2>/dev/null | grep -i navigo)
if [ -z "$NAVIGO_NODES" ]; then
    echo -e "  ${YELLOW}⚠${NC} 没有发现 navigo 节点"
else
    echo -e "  ${GREEN}✓${NC} 发现以下 navigo 节点:"
    echo "$NAVIGO_NODES" | while read node; do
        echo -e "    - ${node}"
    done
fi

# 步骤 5: 检查数据发布频率
echo ""
echo -e "${GREEN}[5/6] 检查数据发布频率...${NC}"

# 检查 odom
if echo "$ALL_TOPICS" | grep -q "^/odom/current_pose$"; then
    echo -e "  检查 /odom/current_pose..."
    ODOM_FREQ=$(timeout 2 ros2 topic hz /odom/current_pose 2>/dev/null | head -1)
    if [ -n "$ODOM_FREQ" ]; then
        echo -e "    ${GREEN}✓${NC} ${ODOM_FREQ}"
    else
        echo -e "    ${YELLOW}⚠${NC} 无数据或频率太低"
    fi
fi

# 检查 laser_scan
if echo "$ALL_TOPICS" | grep -q "^/laser_scan$"; then
    echo -e "  检查 /laser_scan..."
    LASER_FREQ=$(timeout 2 ros2 topic hz /laser_scan 2>/dev/null | head -1)
    if [ -n "$LASER_FREQ" ]; then
        echo -e "    ${GREEN}✓${NC} ${LASER_FREQ}"
    else
        echo -e "    ${YELLOW}⚠${NC} 无数据或频率太低"
    fi
fi

# 检查 TF
if echo "$ALL_TOPICS" | grep -q "^/tf$"; then
    echo -e "  检查 /tf..."
    TF_FREQ=$(timeout 2 ros2 topic hz /tf 2>/dev/null | head -1)
    if [ -n "$TF_FREQ" ]; then
        echo -e "    ${GREEN}✓${NC} ${TF_FREQ}"
    else
        echo -e "    ${YELLOW}⚠${NC} 无数据或频率太低"
    fi
fi

# 步骤 6: 生成诊断报告
echo ""
echo -e "${GREEN}[6/6] 生成诊断报告...${NC}"
echo ""
echo -e "${BLUE}关键发现:${NC}"

# 检查 odom
if echo "$ALL_TOPICS" | grep -q "^/odom/current_pose$"; then
    echo -e "  ${GREEN}✓${NC} /odom/current_pose 存在 - 可以直接使用"
else
    echo -e "  ${RED}✗${NC} /odom/current_pose 不存在 - 需要检查配置"
fi

# 检查 TF
if echo "$ALL_TOPICS" | grep -q "^/tf$"; then
    echo -e "  ${GREEN}✓${NC} /tf 存在 - TF树正常发布"
else
    echo -e "  ${RED}✗${NC} /tf 不存在 - TF树有问题"
fi

# 检查 laser_scan
if echo "$ALL_TOPICS" | grep -q "^/laser_scan$"; then
    echo -e "  ${GREEN}✓${NC} /laser_scan 存在 - 避障功能正常"
else
    echo -e "  ${RED}✗${NC} /laser_scan 不存在 - 无法避障"
fi

echo ""
echo -e "${BLUE}========================================================${NC}"
echo -e "${GREEN}  运行诊断命令...${NC}"
echo -e "${BLUE}========================================================${NC}"
echo ""

# 显示实用命令
cat << EOF

# 查看 navigo 正在订阅什么
ros2 node info /navigo_planner_server
ros2 node info /navigo_controller_server
ros2 node info /navigo_bt_navigator

# 查看 navigo 正在发布什么
ros2 topic list | grep navigo

# 测试发送一个导航目标
ros2 action list | grep navigate
ros2 action info /navigate_to_pose

# 查看导航错误
ros2 topic echo /navigo/ea/cmn/intf/nav_error

# 查看 TF 树
ros2 run tf2_tools view_frames
ros2 topic echo /tf --once

# 测试发送速度命令
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.1}, angular: {z: 0.0}}" --once

# 查看地图
ros2 topic echo /map --once

EOF

echo -e "${BLUE}========================================================${NC}"
echo -e "${GREEN}  诊断完成！${NC}"
echo -e "${BLUE}========================================================${NC}"
