#include <chrono>
#include <cmath>
#include <cstdio>
#include <thread>

#include <opencv2/opencv.hpp>

#include "io/ros_gimbal.hpp"
#include "tools/exiter.hpp"
#include "tools/logger.hpp"
#include "tools/math_tools.hpp"

// 只测"自瞄 ↔ 下位机"这条链路：不加载相机/模型，直接按正弦给云台一个小角度指令，
// 同时把 IMU 与关节角打印出来。用来确认 RosGimbal 已经跑通再上整机。
//
//   ./build/ros_gimbal_test configs/sentry.yaml
//
const std::string keys =
  "{help h usage ? |                     | 输出命令行参数说明}"
  "{amp a          | 0.05                | 正弦幅值(rad)}"
  "{freq           | 0.25                | 正弦频率(Hz)}"
  "{@config-path   | configs/sentry.yaml | yaml 配置文件路径}";

int main(int argc, char * argv[])
{
  cv::CommandLineParser cli(argc, argv, keys);
  if (cli.has("help")) {
    cli.printMessage();
    return 0;
  }
  auto config_path = cli.get<std::string>(0);
  const double amp = cli.get<double>("amp");
  const double freq = cli.get<double>("freq");

  tools::Exiter exiter;
  io::RosGimbal gimbal(config_path);

  const auto t0 = std::chrono::steady_clock::now();
  auto next_log = t0;

  // 记住初始姿态，围绕它做正弦；注意指令是"世界系绝对角"，
  // 不能写成 imu + 偏移，否则经 RosGimbal 的相对角换算会变成积分器。
  Eigen::Vector3d ypr0 = Eigen::Vector3d::Zero();
  {
    const auto q = gimbal.imu_at(std::chrono::steady_clock::now());
    ypr0 = tools::eulers(q, 2, 1, 0);
  }
  tools::logger()->info("center: yaw={:+.4f} pitch={:+.4f}", ypr0[0], ypr0[1]);

  while (!exiter.exit()) {
    const auto t = std::chrono::steady_clock::now();
    const Eigen::Quaterniond q = gimbal.imu_at(t);
    const Eigen::Vector3d ypr = tools::eulers(q, 2, 1, 0);  // yaw pitch roll

    const double phase = 2 * M_PI * freq * tools::delta_time(t, t0);
    io::Command cmd{true, false, ypr0[0] + amp * std::sin(phase), ypr0[1]};
    gimbal.send(cmd);

    if (t >= next_log) {
      next_log = t + std::chrono::milliseconds(500);
      tools::logger()->info(
        "imu yaw={:+.4f} pitch={:+.4f} | cmd yaw={:+.4f} pitch={:+.4f}", ypr[0], ypr[1], cmd.yaw,
        cmd.pitch);
    }

    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }

  return 0;
}
