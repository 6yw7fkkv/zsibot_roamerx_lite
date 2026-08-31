/**
 * @file move_3s.cpp
 * @brief 极简测试：持续发送速度指令，让机器狗持续移动指定时间
 *
 * 修改参数即可改变运动，程序会以 50Hz 频率持续发送速度指令。
 *
 * 编译：g++ -std=c++11 -o move_3s move_3s.cpp -lzsibot_sdk -lpthread
 * 运行：./move_3s
 */

#include <iostream>
#include <thread>
#include <chrono>
#include "zsibot_sdk/zsibot_api.h"

using namespace zsibot;

int main()
{
    // ========== 修改参数 ==========
    float FORWARD  = 0.5;   // 前进速度
    float TURN     = 0.0;   // 转向角速度
    float LATERAL  = 0.2;   // 平移速度
    float DURATION = 3.0;   // 持续秒数
    // ===============================

    ZsibotExecutor zsibot_exec;

    // 如果机器狗未站立，取消下面注释
     zsibot_exec.SetCmd(CmdCode::CMD_STAND_UP);
     std::this_thread::sleep_for(std::chrono::seconds(3));

    std::cout << "开始移动：前进=" << FORWARD << ", 转向=" << TURN
              << ", 平移=" << LATERAL << "，持续 " << DURATION << " 秒" << std::endl;

    // 记录开始时间
    auto start = std::chrono::steady_clock::now();
    auto duration_ms = std::chrono::milliseconds(static_cast<int>(DURATION * 1000));

    // 循环发送速度指令，直到超时
    while (std::chrono::steady_clock::now() - start < duration_ms) {
        zsibot_exec.SetRemote({FORWARD, TURN, LATERAL, 0}, std::array<float32_t, 14>{0});
        std::this_thread::sleep_for(std::chrono::milliseconds(20)); // 50Hz 发送频率
    }

    // 停止
    std::cout << "停止移动" << std::endl;
    zsibot_exec.SetRemote({0, 0, 0, 0}, std::array<float32_t, 14>{0});

    return 0;
}