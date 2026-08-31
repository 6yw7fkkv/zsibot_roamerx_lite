/**
 * @file cmd_vel_bridge.cpp
 * @brief ROS2 桥接：带详细调试输出，用于排查控狗失败问题
 *
 * 调试步骤：
 * 1. 检查 SDK 连接（获取序列号/电量）
 * 2. 切换遥控模式并验证（打印模式值，由用户对照 SDK 枚举定义）
 * 3. 执行站立并验证
 * 4. 收到 /cmd_vel 时打印速度值
 * 5. 调用 SetRemote 后打印确认
 */

#include <memory>
#include <thread>
#include <chrono>
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include "zsibot_sdk/zsibot_api.h"

using namespace zsibot;

class CmdVelBridge : public rclcpp::Node
{
public:
    CmdVelBridge() : Node("cmd_vel_bridge")
    {
        // -------- 1. 创建执行器并检查连接 ----------
        executor_ = std::make_shared<ZsibotExecutor>();
        RCLCPP_INFO(this->get_logger(), "[调试] ZsibotExecutor 创建完成，默认IP=192.168.234.1");

        // 通过获取序列号和电量验证网络连接是否成功
        std::string sn = executor_->GetSn();
        int power = executor_->GetPower();
        if (sn.empty() || power < 0) {
            RCLCPP_WARN(this->get_logger(), "[调试] ?? 获取序列号/电量失败，请检查网络连接或IP地址！");
            RCLCPP_WARN(this->get_logger(), "[调试]    序列号: '%s'，电量: %d%%", sn.c_str(), power);
        } else {
            RCLCPP_INFO(this->get_logger(), "[调试] ? 连接成功！序列号: %s，电量: %d%%", sn.c_str(), power);
        }

        // -------- 2. 切换至遥控模式 ----------
        RCLCPP_INFO(this->get_logger(), "[调试] 正在切换至遥控模式 (CMD_REMOTE_CONTROL_RIGHT)...");
        executor_->SetCmd(CmdCode::CMD_REMOTE_CONTROL_RIGHT);
        std::this_thread::sleep_for(std::chrono::milliseconds(500));

        // 验证模式：打印当前控制模式值，请对照 SDK 中 ControlMode 枚举定义
        auto ctrl_mode = executor_->GetControlMode();
        RCLCPP_INFO(this->get_logger(), "[调试] 当前控制模式值: %d (请对照SDK中ControlMode枚举确认是否为遥控模式)",
                    static_cast<int>(ctrl_mode));

        // -------- 3. 执行站立动作 ----------
        RCLCPP_INFO(this->get_logger(), "[调试] 正在执行站立 (CMD_STAND_UP)...");
        executor_->SetCmd(CmdCode::CMD_STAND_UP);
        std::this_thread::sleep_for(std::chrono::seconds(2));

        // 检查当前功能模式（可选）
        auto func_mode = executor_->GetFunctionMode();
        RCLCPP_INFO(this->get_logger(), "[调试] 当前功能模式: %d", static_cast<int>(func_mode));

        // -------- 4. 订阅 /cmd_vel ----------
        subscription_ = this->create_subscription<geometry_msgs::msg::Twist>(
            "/cmd_vel", 10,
            std::bind(&CmdVelBridge::cmd_vel_callback, this, std::placeholders::_1)
        );
        RCLCPP_INFO(this->get_logger(), "[调试] ? 订阅 /cmd_vel 完成，桥接已就绪，等待指令...");
        RCLCPP_INFO(this->get_logger(), "[调试] 提示：请使用 'ros2 topic pub /cmd_vel ...' 发送速度指令");
    }

private:
    std::shared_ptr<ZsibotExecutor> executor_;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr subscription_;

    void cmd_vel_callback(const geometry_msgs::msg::Twist::SharedPtr msg)
    {
        // -------- 5. 打印接收到的速度值 ----------
        float vx = msg->linear.x;
        float vy = msg->linear.y;
        float wz = msg->angular.z;
        RCLCPP_INFO(this->get_logger(), "[调试] ?? 收到 /cmd_vel: linear.x=%.3f, linear.y=%.3f, angular.z=%.3f",
                    vx, vy, wz);

        // -------- 6. 调用 SetRemote 并打印参数 ----------
        // 注意参数顺序：{vx, wz, vy, 0}，与 remote_control 示例一致
        std::array<float32_t, 4> vel = {vx, vy, wz, 0.0f};
        RCLCPP_INFO(this->get_logger(), "[调试] ?? 发送 SetRemote: {%.3f, %.3f, %.3f, 0}", vel[0], vel[1], vel[2]);
        executor_->SetRemote(vel, std::array<float32_t, 14>{0});
    }
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<CmdVelBridge>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}