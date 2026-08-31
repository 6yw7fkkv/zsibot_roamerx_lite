#include <chrono>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/quaternion.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/vector3.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "tf2_ros/transform_broadcaster.h"
#include "tf2/LinearMath/Quaternion.h"

#include "robots_dog_msgs/msg/high_level_robot_state.hpp"
#include "robots_dog_msgs/msg/high_level_cmd.hpp"

using namespace std::chrono_literals;

class HardwareBridgeNode : public rclcpp::Node
{
public:
    HardwareBridgeNode()
        : Node("hardware_bridge_node"),
          current_mode_(170),          // ← 默认空闲模式，按你的机器人改
          nav_mode_(171),              // ← 导航模式码，按你的机器人改
          idle_mode_(170)              // ← 空闲模式码
    {
        // ==================== 参数声明 ====================
        this->declare_parameter<std::string>("odom_frame", "odom");
        this->declare_parameter<std::string>("base_frame", "base_link");
        this->declare_parameter<bool>("publish_tf", true);
        this->declare_parameter<bool>("publish_odom", true);

        odom_frame_ = this->get_parameter("odom_frame").as_string();
        base_frame_ = this->get_parameter("base_frame").as_string();
        publish_tf_ = this->get_parameter("publish_tf").as_bool();
        publish_odom_ = this->get_parameter("publish_odom").as_bool();

        // ==================== 订阅器 ====================

        // ① 订阅机器狗状态 → 转为 Odometry + TF
        state_sub_ = this->create_subscription<robots_dog_msgs::msg::HighLevelRobotState>(
            "/highlevel_robotstate", rclcpp::QoS(10),
            std::bind(&HardwareBridgeNode::stateCallback, this, std::placeholders::_1));

        // ② 订阅 navigo 的 cmd_vel → 转为 HighLevelCmd
        cmd_vel_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
            "/cmd_vel", rclcpp::QoS(10),
            std::bind(&HardwareBridgeNode::cmdVelCallback, this, std::placeholders::_1));

        // ==================== 发布器 ====================

        // 发布 Odometry (给 navigo 用)
        odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>(
            "/odom/current_pose", 10);

        // 发布 TF
        tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(this);

        // ③ 发布 HighLevelCmd (给机器狗)
        cmd_pub_ = this->create_publisher<robots_dog_msgs::msg::HighLevelCmd>(
            "/highlevel_cmd", 10);

        // ==================== 模式管理定时器 (10Hz) ====================
        // 超过 1 秒没收到 cmd_vel 就切回空闲模式
        timer_ = this->create_wall_timer(
            100ms, std::bind(&HardwareBridgeNode::modeTimerCallback, this));

        last_cmd_vel_time_ = this->get_clock()->now();

        RCLCPP_INFO(this->get_logger(), "Hardware Bridge Node 已启动");
        RCLCPP_INFO(this->get_logger(), "订阅: /highlevel_robotstate, /cmd_vel");
        RCLCPP_INFO(this->get_logger(), "发布: /odom/current_pose, /tf, /highlevel_cmd");
    }

private:
    // ==================== ① 状态回调 ====================
    void stateCallback(const robots_dog_msgs::msg::HighLevelRobotState::SharedPtr msg)
    {
        auto now = this->get_clock()->now();

        if (publish_odom_) {
            nav_msgs::msg::Odometry odom;
            odom.header.stamp = now;
            odom.header.frame_id = odom_frame_;
            odom.child_frame_id = base_frame_;

            // 位置 — 直接从 pos 取
            odom.pose.pose.position.x = msg->pos.x;
            odom.pose.pose.position.y = msg->pos.y;
            odom.pose.pose.position.z = msg->pos.z;

            // 姿态 — rpy → 四元数
            geometry_msgs::msg::Quaternion quat =
                eulerToQuaternion(msg->rpy.x, msg->rpy.y, msg->rpy.z);
            odom.pose.pose.orientation = quat;

            // 线速度 (世界坐标系)
            odom.twist.twist.linear.x = msg->vel_world.x;
            odom.twist.twist.linear.y = msg->vel_world.y;
            odom.twist.twist.linear.z = msg->vel_world.z;

            // 角速度
            odom.twist.twist.angular.x = msg->gyro.x;
            odom.twist.twist.angular.y = msg->gyro.y;
            odom.twist.twist.angular.z = msg->gyro.z;

            odom_pub_->publish(odom);
        }

        // 发布 TF: odom → base_link
        if (publish_tf_) {
            geometry_msgs::msg::TransformStamped tf;
            tf.header.stamp = now;
            tf.header.frame_id = odom_frame_;
            tf.child_frame_id = base_frame_;
            tf.transform.translation.x = msg->pos.x;
            tf.transform.translation.y = msg->pos.y;
            tf.transform.translation.z = msg->pos.z;

            geometry_msgs::msg::Quaternion quat =
                eulerToQuaternion(msg->rpy.x, msg->rpy.y, msg->rpy.z);
            tf.transform.rotation = quat;

            tf_broadcaster_->sendTransform(tf);
        }
    }

    // ==================== ② 命令回调 ====================
    void cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg)
    {
        last_cmd_vel_time_ = this->get_clock()->now();

        // 切到导航模式
        if (current_mode_ != nav_mode_) {
            current_mode_ = nav_mode_;
            RCLCPP_INFO(this->get_logger(), "切换到导航模式 (%d)", nav_mode_);
        }

        // 构造 HighLevelCmd
        robots_dog_msgs::msg::HighLevelCmd cmd;
        cmd.control_mode = current_mode_;
        cmd.motion_mode = 1;              // ← 按你的机器狗运动模式定义调整
        cmd.cmd_vel.x = msg->linear.x;
        cmd.cmd_vel.y = msg->linear.y;
        cmd.cmd_vel.z = msg->linear.z;
        cmd.cmd_angular.x = 0.0;
        cmd.cmd_angular.y = 0.0;
        cmd.cmd_angular.z = msg->angular.z;

        cmd_pub_->publish(cmd);
    }

    // ==================== ③ 模式管理 ====================
    void modeTimerCallback()
    {
        auto now = this->get_clock()->now();
        auto elapsed = (now - last_cmd_vel_time_).seconds();

        int old_mode = current_mode_;
        int new_mode;
        if (elapsed < 1.0) {
            new_mode = nav_mode_;      // 1 秒内有 cmd_vel → 导航模式
        } else {
            new_mode = idle_mode_;     // 超时 → 空闲模式
        }

        if (new_mode != old_mode) {
            current_mode_ = new_mode;
            
            // 【安全改进】发送停止指令
            robots_dog_msgs::msg::HighLevelCmd stop_cmd;
            stop_cmd.control_mode = idle_mode_;
            stop_cmd.motion_mode = 1;
            stop_cmd.cmd_vel.x = 0.0;
            stop_cmd.cmd_vel.y = 0.0;
            stop_cmd.cmd_vel.z = 0.0;
            stop_cmd.cmd_angular.x = 0.0;
            stop_cmd.cmd_angular.y = 0.0;
            stop_cmd.cmd_angular.z = 0.0;
            cmd_pub_->publish(stop_cmd);
            
            RCLCPP_INFO(this->get_logger(), "模式切换: %d → %d (已发送停止指令)", old_mode, new_mode);
        }
    }

    // ==================== 工具函数 ====================
    geometry_msgs::msg::Quaternion eulerToQuaternion(
        double roll, double pitch, double yaw)
    {
        geometry_msgs::msg::Quaternion q;
        double cy = cos(yaw * 0.5);
        double sy = sin(yaw * 0.5);
        double cp = cos(pitch * 0.5);
        double sp = sin(pitch * 0.5);
        double cr = cos(roll * 0.5);
        double sr = sin(roll * 0.5);

        q.w = cr * cp * cy + sr * sp * sy;
        q.x = sr * cp * cy - cr * sp * sy;
        q.y = cr * sp * cy + sr * cp * sy;
        q.z = cr * cp * sy - sr * sp * cy;
        return q;
    }

    // ==================== 成员变量 ====================
    std::string odom_frame_;
    std::string base_frame_;
    bool publish_tf_;
    bool publish_odom_;

    int current_mode_;
    int nav_mode_;
    int idle_mode_;

    rclcpp::Time last_cmd_vel_time_;

    // 订阅器
    rclcpp::Subscription<robots_dog_msgs::msg::HighLevelRobotState>::SharedPtr state_sub_;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;

    // 发布器
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
    rclcpp::Publisher<robots_dog_msgs::msg::HighLevelCmd>::SharedPtr cmd_pub_;
    std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

    // 定时器
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<HardwareBridgeNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}