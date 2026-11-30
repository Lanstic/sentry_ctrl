#ifndef IO__ROS_GIMBAL_HPP
#define IO__ROS_GIMBAL_HPP

#include <Eigen/Geometry>
#include <atomic>
#include <chrono>
#include <mutex>
#include <string>
#include <thread>

#include <example_interfaces/msg/u_int8.hpp>
#include <rclcpp/executors/single_threaded_executor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/bool.hpp>

#include "io/command.hpp"
#include "tools/thread_safe_queue.hpp"

namespace io
{
// rclcpp::init 必须早于 rclcpp::Node 的构造，所以放在基类里（基类先于 Node 构造）
struct RosInit
{
  RosInit();
  ~RosInit();

  static bool & owned();
};

/**
 * 用 ROS 2 话题替代 io::CBoard 的上下位机接口（下位机 = sentry_ctrl，走 standard_robot_pp_ros2）。
 *
 * 上行：
 *   /serial/imu                 (0x02) 四元数 + 角速度
 *   /serial/gimbal_joint_state  (0x02+0x0C) position[0..3] =
 *        gimbal_pitch_joint / gimbal_yaw_joint           ← IMU 世界系绝对角
 *        gimbal_pitch_odom_joint / gimbal_yaw_odom_joint ← 编码器相对角（固件 0x01 的目标坐标系）
 * 下行：
 *   /cmd_gimbal_joint (JointState) → pp 节点 → 0x01.gimbal.pitch/yaw
 *   /cmd_shoot        (UInt8)      → pp 节点 → 0x01.shoot.fire（注意：当前固件忽略该字段）
 *
 * 对外接口与 io::CBoard 保持一致（imu_at / send / bullet_speed / shoot_mode），
 * 因此 src/sentry.cpp 只需把变量类型换掉。
 */
class RosGimbal : public RosInit, public rclcpp::Node
{
public:
  double bullet_speed;                           // 0x5A 遥测无弹速，取自 yaml
  Mode mode = Mode::auto_aim;                    // 固件不回传工作模式，仅日志用
  ShootMode shoot_mode = ShootMode::left_shoot;  // 哨兵左右枪管偏置选择
  double ft_angle = 0;                           // 无人机专有

  explicit RosGimbal(const std::string & config_path);
  ~RosGimbal() override;

  // 与 CBoard::imu_at 相同语义：按 steady_clock 时间戳在 IMU 队列里插值/短时外推。
  // 注意：IMU 只有 50 Hz，相机 100+ fps，所以不能像 CBoard 那样阻塞等下一帧，
  // 队列取空时用角速度外推（最多 20 ms），保证主循环不被 IMU 限速。
  Eigen::Quaterniond imu_at(std::chrono::steady_clock::time_point timestamp);

  // 与 CBoard::send 相同语义：control=false 时不发布，靠固件 200/500 ms 超时释放云台
  void send(io::Command command);

private:
  struct IMUData
  {
    Eigen::Quaterniond q = Eigen::Quaterniond::Identity();
    Eigen::Vector3d w = Eigen::Vector3d::Zero();
    std::chrono::steady_clock::time_point timestamp = std::chrono::steady_clock::now();
  };

  void imu_callback(const sensor_msgs::msg::Imu::SharedPtr msg);
  void joint_callback(const sensor_msgs::msg::JointState::SharedPtr msg);
  void enable_callback(const std_msgs::msg::Bool::SharedPtr msg);

  tools::ThreadSafeQueue<IMUData> queue_{2000};
  IMUData latest_;
  IMUData prev_;
  bool primed_ = false;

  mutable std::mutex state_mutex_;
  Eigen::Vector3d vision_euler_{0, 0, 0};  // 视觉系 yaw/pitch/roll（与 aimer 输出同系）
  double rel_pitch_ = 0;                   // 编码器相对角
  double rel_yaw_ = 0;
  std::chrono::steady_clock::time_point state_stamp_{};
  bool state_ready_ = false;

  std::atomic<bool> enabled_{true};
  std::atomic<bool> last_shoot_{false};

  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr enable_sub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr cmd_pub_;
  rclcpp::Publisher<example_interfaces::msg::UInt8>::SharedPtr shoot_pub_;

  rclcpp::executors::SingleThreadedExecutor exec_;
  std::thread spin_thread_;

  // yaml
  std::string imu_topic_;
  std::string joint_topic_;
  std::string cmd_topic_;
  std::string shoot_topic_;
  bool command_absolute_ = false;  // true 需要固件是绝对角(GYRO)模式
  double pitch_sign_ = 1.0;
  double yaw_sign_ = 1.0;
  double stale_timeout_ = 0.3;  // s，遥测超时后不再发指令
  bool first_send_logged_ = false;
};

}  // namespace io

#endif  // IO__ROS_GIMBAL_HPP
