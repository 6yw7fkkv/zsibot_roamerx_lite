/**
 * @file cmd_vel_bridge.cpp
 * @brief ROS2 桥接节点：订阅 /cmd_vel → 调用 zsibot_sdk 控制轮式机器狗
 * @version 3.0 (主线程初始化 + 模型路径修正)
 */

#include <memory>
#include <chrono>
#include <cmath>
#include <thread>
#include <mutex>
#include <atomic>
#include <unistd.h>   // for chdir
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include "zsibot_sdk/zsibot_api.h"

using namespace zsibot;
using namespace std::chrono_literals;

class CmdVelBridge : public rclcpp::Node
{
public:
    CmdVelBridge() : Node("cmd_vel_bridge"), running_(true)
    {
        // ---------- 声明参数 ----------
        this->declare_parameter<std::string>("local_ip", "192.168.234.234");
        this->declare_parameter<int>("local_port", 43988);
        this->declare_parameter<std::string>("dog_ip", "192.168.234.1");
        this->declare_parameter<double>("max_linear_vel", 1.0);
        this->declare_parameter<double>("max_angular_vel", 0.25);
        this->declare_parameter<double>("deadzone", 0.03);
        this->declare_parameter<double>("min_move_duration", 0.2);
        this->declare_parameter<double>("filter_alpha", 0.3);
        this->declare_parameter<double>("cmd_timeout", 0.3);

        local_ip_ = this->get_parameter("local_ip").as_string();
        local_port_ = this->get_parameter("local_port").as_int();
        dog_ip_ = this->get_parameter("dog_ip").as_string();
        max_v_ = this->get_parameter("max_linear_vel").as_double();
        max_w_ = this->get_parameter("max_angular_vel").as_double();
        deadzone_ = this->get_parameter("deadzone").as_double();
        min_move_duration_ = this->get_parameter("min_move_duration").as_double();
        alpha_ = this->get_parameter("filter_alpha").as_double();
        cmd_timeout_ = this->get_parameter("cmd_timeout").as_double();

        // ---------- SDK 速度硬上限 ----------
        MAX_VX_ = 3.7;
        MAX_VY_ = 1.0;
        MAX_WZ_ = 3.0;
        MIN_VX_ = 0.05;
        MIN_VY_ = 0.1;
        MIN_WZ_ = 0.1;

        // ---------- 创建 SDK 执行器 ----------
        create_executor();

        // ---------- 状态变量 ----------
        connected_ = false;
        init_done_ = false;
        is_moving_ = false;
        last_nonzero_time_ = this->now().seconds();
        last_cmd_time_ = this->now().seconds();

        f_vx_ = 0.0;
        f_vy_ = 0.0;
        f_wz_ = 0.0;
        last_cmd_ = {0.0, 0.0, 0.0};

        // ---------- 【关键】主线程直接执行初始化（阻塞，但保证不卡死） ----------
        init_robot();

        // ---------- 创建订阅和定时器 ----------
        subscription_ = this->create_subscription<geometry_msgs::msg::Twist>(
            "/cmd_vel", 10, std::bind(&CmdVelBridge::cmd_vel_callback, this, std::placeholders::_1));

        timeout_timer_ = this->create_wall_timer(100ms, std::bind(&CmdVelBridge::timeout_check, this));
        health_timer_ = this->create_wall_timer(1s, std::bind(&CmdVelBridge::health_check, this));

        RCLCPP_INFO(this->get_logger(), "桥接启动（主线程初始化版）");
        RCLCPP_INFO(this->get_logger(), "滤波系数: %.2f, 死区: %.3f", alpha_, deadzone_);
        RCLCPP_INFO(this->get_logger(), "保持时间: %.1fs, 超时阈值: %.1fs",
                    min_move_duration_, cmd_timeout_);
    }

    ~CmdVelBridge()
    {
        running_ = false;
        stop_robot();
        RCLCPP_INFO(this->get_logger(), "节点已停止");
    }

private:
    std::shared_ptr<ZsibotExecutor> executor_;
    std::mutex executor_mutex_;

    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr subscription_;
    rclcpp::TimerBase::SharedPtr timeout_timer_;
    rclcpp::TimerBase::SharedPtr keep_alive_timer_;
    rclcpp::TimerBase::SharedPtr health_timer_;

    std::string local_ip_;
    int local_port_;
    std::string dog_ip_;
    double max_v_, max_w_;
    double deadzone_;
    double min_move_duration_;
    double alpha_;
    double cmd_timeout_;

    double MAX_VX_, MAX_VY_, MAX_WZ_;
    double MIN_VX_, MIN_VY_, MIN_WZ_;

    std::atomic<bool> connected_;
    std::atomic<bool> init_done_;
    std::atomic<bool> is_moving_;
    std::atomic<bool> running_;
    double last_nonzero_time_;
    double last_cmd_time_;

    double f_vx_, f_vy_, f_wz_;
    std::array<double, 3> last_cmd_;

    // ---------- 辅助函数 ----------
    void create_executor()
    {
        std::lock_guard<std::mutex> lock(executor_mutex_);
        try {
            // 【关键】切换工作目录到 SDK 根目录，以便加载模型文件
            const std::string sdk_root = "/home/robot/zsibot_roamerx_lite-main/zsibot_roamerx_lite-main/src/genisom_L1_sdk-main";
            if (chdir(sdk_root.c_str()) != 0) {
                RCLCPP_WARN(this->get_logger(), "无法切换工作目录到 %s，模型可能加载失败", sdk_root.c_str());
            } else {
                RCLCPP_INFO(this->get_logger(), "工作目录已切换到 %s", sdk_root.c_str());
            }

            executor_ = std::make_shared<ZsibotExecutor>(
                zsibot::Role::ROLE_REMOTE,
                dog_ip_,
                8081,
                static_cast<uint32_t>(local_port_)
            );
            RCLCPP_INFO(this->get_logger(), "SDK 执行器创建成功 (目标IP: %s, 接收端口: %d)", dog_ip_.c_str(), local_port_);
        } catch (const std::exception& e) {
            RCLCPP_ERROR(this->get_logger(), "创建 SDK 执行器失败: %s", e.what());
            executor_.reset();
        }
    }

    void init_robot()
    {
        if (!executor_) {
            RCLCPP_ERROR(this->get_logger(), "Executor 未创建，无法初始化");
            return;
        }

        try {
            RCLCPP_INFO(this->get_logger(), "开始初始化机器人（遥控模式 + 站立）...");
            executor_->SetCmd(CmdCode::CMD_REMOTE_CONTROL_RIGHT);
            std::this_thread::sleep_for(500ms);
            executor_->SetCmd(CmdCode::CMD_STAND_UP);
            std::this_thread::sleep_for(4s);
            connected_ = true;
            init_done_ = true;
            RCLCPP_INFO(this->get_logger(), "? 机器人初始化完成（站立）");
        } catch (const std::exception& e) {
            RCLCPP_ERROR(this->get_logger(), "初始化失败: %s", e.what());
            connected_ = false;
            init_done_ = false;
        }
    }

    void reconnect()
    {
        if (!running_) return;
        RCLCPP_WARN(this->get_logger(), "尝试重新连接机器人...");
        {
            std::lock_guard<std::mutex> lock(executor_mutex_);
            executor_.reset();
        }
        create_executor();
        if (executor_) {
            init_robot();  // 直接在主线程中重新初始化
        } else {
            RCLCPP_ERROR(this->get_logger(), "重新创建执行器失败，稍后重试");
        }
    }

    void health_check()
    {
        if (!running_) return;
        if (connected_ && !executor_) {
            connected_ = false;
            RCLCPP_WARN(this->get_logger(), "检测到执行器丢失，触发重连");
            reconnect();
        }
        if (!connected_ && !init_done_) {
            static auto last_attempt = std::chrono::steady_clock::now();
            auto now = std::chrono::steady_clock::now();
            if (now - last_attempt > 5s) {
                last_attempt = now;
                reconnect();
            }
        }
    }

    void stop_robot()
    {
        std::lock_guard<std::mutex> lock(executor_mutex_);
        if (executor_) {
            try {
                executor_->SetRemote({0.0, 0.0, 0.0, 0.0}, std::array<float, 14>{0});
            } catch (...) {}
        }
    }

    bool send_velocity(float vx, float vy, float wz)
    {
        if (!connected_ || !executor_) return false;
        try {
            executor_->SetRemote({vx, wz, vy, 0.0}, std::array<float, 14>{0});
            return true;
        } catch (const std::exception& e) {
            RCLCPP_WARN(this->get_logger(), "发送速度失败: %s", e.what());
            connected_ = false;
            return false;
        }
    }

    double force_valid(double raw, double max_abs, double min_abs)
    {
        double abs_raw = std::abs(raw);
        if (abs_raw < deadzone_) return 0.0;
        if (abs_raw < min_abs) return (raw > 0) ? min_abs : -min_abs;
        double clamped = std::max(min_abs, std::min(abs_raw, max_abs));
        return (raw > 0) ? clamped : -clamped;
    }

    void force_stop(const std::string& reason)
    {
        if (!is_moving_) return;
        RCLCPP_INFO(this->get_logger(), "?? %s", reason.c_str());
        stop_robot();
        is_moving_ = false;
        if (keep_alive_timer_) {
            keep_alive_timer_->cancel();
            keep_alive_timer_.reset();
        }
        last_cmd_ = {0.0, 0.0, 0.0};
    }

    void timeout_check()
    {
        if (!connected_ || !is_moving_) return;
        double now = this->now().seconds();
        if (now - last_cmd_time_ > cmd_timeout_) {
            force_stop("指令超时 (>" + std::to_string(cmd_timeout_) + "s 无新指令)");
        }
    }

    void start_keep_alive()
    {
        if (!keep_alive_timer_ && connected_) {
            keep_alive_timer_ = this->create_wall_timer(
                50ms, [this]() {
                    if (!connected_ || is_moving_) return;
                    send_velocity(0.0, 0.0, 0.0);
                });
            RCLCPP_INFO(this->get_logger(), "?? 心跳启动");
        }
    }

    // ---------- /cmd_vel 回调 ----------
    void cmd_vel_callback(const geometry_msgs::msg::Twist::SharedPtr msg)
    {
        if (!init_done_) {
            RCLCPP_DEBUG(this->get_logger(), "机器人尚未就绪，忽略指令");
            return;
        }

        last_cmd_time_ = this->now().seconds();

        double raw_vx = msg->linear.x;
        double raw_vy = msg->linear.y;
        double raw_wz = msg->angular.z;

        if (!connected_) {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000, "连接断开，等待重连...");
            return;
        }

        // 限幅
        raw_vx = std::max(-max_v_, std::min(max_v_, raw_vx));
        raw_vy = std::max(-max_v_, std::min(max_v_, raw_vy));
        raw_wz = std::max(-max_w_, std::min(max_w_, raw_wz));

        // 低通滤波
        f_vx_ = alpha_ * raw_vx + (1 - alpha_) * f_vx_;
        f_vy_ = alpha_ * raw_vy + (1 - alpha_) * f_vy_;
        f_wz_ = alpha_ * raw_wz + (1 - alpha_) * f_wz_;

        bool is_zero = (std::abs(f_vx_) < deadzone_ &&
                        std::abs(f_vy_) < deadzone_ &&
                        std::abs(f_wz_) < deadzone_);

        double now = this->now().seconds();

        if (is_zero) {
            if (is_moving_) {
                if (now - last_nonzero_time_ < min_move_duration_) {
                    send_velocity(last_cmd_[0], last_cmd_[1], last_cmd_[2]);
                    return;
                } else {
                    force_stop("全零指令（保持期已过）");
                    return;
                }
            } else {
                return;
            }
        }

        // 非零指令
        last_nonzero_time_ = now;

        double vx = force_valid(f_vx_, MAX_VX_, MIN_VX_);
        double vy = force_valid(f_vy_, MAX_VY_, MIN_VY_);
        double wz = force_valid(f_wz_, MAX_WZ_, MIN_WZ_);

        last_cmd_ = {vx, vy, wz};

        if (!is_moving_) {
            RCLCPP_INFO(this->get_logger(), "?? 进入运动模式");
            is_moving_ = true;
            start_keep_alive();
        }

        if (!send_velocity(vx, vy, wz)) {
            RCLCPP_WARN(this->get_logger(), "速度发送失败，将触发重连");
        }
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