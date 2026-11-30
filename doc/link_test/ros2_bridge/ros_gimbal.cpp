#include "io/ros_gimbal.hpp"

#include <algorithm>
#include <cmath>

#include "tools/logger.hpp"
#include "tools/math_tools.hpp"
#include "tools/yaml.hpp"

namespace io
{
namespace
{
template <typename T>
T read_or(const YAML::Node & yaml, const std::string & key, const T & fallback)
{
  if (yaml[key]) return yaml[key].as<T>();
  tools::logger()->warn("[RosGimbal] '{}' missing in yaml, using default", key);
  return fallback;
}
}  // namespace

RosInit::RosInit()
{
  if (!rclcpp::ok()) {
    rclcpp::init(0, nullptr);
    owned() = true;
  }
}

RosInit::~RosInit()
{
  // 由 RosGimbal 的析构函数负责 shutdown，这里只做兜底
}

bool & RosInit::owned()
{
  static bool value = false;
  return value;
}

RosGimbal::RosGimbal(const std::string & config_path) : Node("sp_vision_gimbal")
{
  auto yaml = tools::load(config_path);

  bullet_speed = read_or<double>(yaml, "bullet_speed", 15.0);
  imu_topic_ = read_or<std::string>(yaml, "imu_topic", "/serial/imu");
  joint_topic_ = read_or<std::string>(yaml, "joint_state_topic", "/serial/gimbal_joint_state");
  cmd_topic_ = read_or<std::string>(yaml, "gimbal_cmd_topic", "/cmd_gimbal_joint");
  shoot_topic_ = read_or<std::string>(yaml, "shoot_cmd_topic", "/cmd_shoot");
  const auto enable_topic = read_or<std::string>(yaml, "autoaim_enable_topic", "");
  command_absolute_ = read_or<bool>(yaml, "gimbal_cmd_frame_absolute", false);
  pitch_sign_ = read_or<double>(yaml, "pitch_sign", 1.0);
  yaw_sign_ = read_or<double>(yaml, "yaw_sign", 1.0);
  stale_timeout_ = read_or<double>(yaml, "telemetry_timeout", 0.3);

  imu_sub_ = this->create_subscription<sensor_msgs::msg::Imu>(
    imu_topic_, 10, std::bind(&RosGimbal::imu_callback, this, std::placeholders::_1));
  joint_sub_ = this->create_subscription<sensor_msgs::msg::JointState>(
    joint_topic_, 10, std::bind(&RosGimbal::joint_callback, this, std::placeholders::_1));
  if (!enable_topic.empty()) {
    enable_sub_ = this->create_subscription<std_msgs::msg::Bool>(
      enable_topic, 10, std::bind(&RosGimbal::enable_callback, this, std::placeholders::_1));
  }
  cmd_pub_ = this->create_publisher<sensor_msgs::msg::JointState>(cmd_topic_, 10);
  shoot_pub_ = this->create_publisher<example_interfaces::msg::UInt8>(shoot_topic_, 10);

  exec_.add_node(this->get_node_base_interface());
  spin_thread_ = std::thread([this]() { exec_.spin(); });

  tools::logger()->info(
    "[RosGimbal] in: {} + {} | out: {} + {}", imu_topic_, joint_topic_, cmd_topic_, shoot_topic_);
  tools::logger()->info(
    "[RosGimbal] bullet_speed={:.2f} m/s (from yaml), frame_absolute={}", bullet_speed,
    command_absolute_);
}

RosGimbal::~RosGimbal()
{
  exec_.cancel();
  if (spin_thread_.joinable()) spin_thread_.join();
  if (RosInit::owned() && rclcpp::ok()) rclcpp::shutdown();
}

void RosGimbal::imu_callback(const sensor_msgs::msg::Imu::SharedPtr msg)
{
  Eigen::Quaterniond q(
    msg->orientation.w, msg->orientation.x, msg->orientation.y, msg->orientation.z);
  if (!q.coeffs().allFinite() || std::abs(q.norm() - 1.0) > 1e-2) return;
  q.normalize();

  const Eigen::Vector3d w(
    msg->angular_velocity.x, msg->angular_velocity.y, msg->angular_velocity.z);
  const auto now = std::chrono::steady_clock::now();

  queue_.push({q, w, now});

  std::lock_guard<std::mutex> lock(state_mutex_);
  vision_euler_ = tools::eulers(q, 2, 1, 0);  // yaw, pitch, roll
  state_stamp_ = now;
  state_ready_ = true;
}

void RosGimbal::joint_callback(const sensor_msgs::msg::JointState::SharedPtr msg)
{
  if (msg->position.empty()) return;

  std::lock_guard<std::mutex> lock(state_mutex_);

  // pp 节点的命名：gimbal_*_joint = IMU 绝对角，gimbal_*_odom_joint = 编码器相对角
  bool got_pitch = false;
  bool got_yaw = false;
  for (size_t i = 0; i < msg->name.size() && i < msg->position.size(); ++i) {
    if (msg->name[i] == "gimbal_pitch_odom_joint") {
      rel_pitch_ = msg->position[i];
      got_pitch = true;
    } else if (msg->name[i] == "gimbal_yaw_odom_joint") {
      rel_yaw_ = msg->position[i];
      got_yaw = true;
    }
  }
  // 兜底：名字被改过时按固定下标取（[2]=pitch, [3]=yaw）
  if ((!got_pitch || !got_yaw) && msg->position.size() >= 4) {
    rel_pitch_ = msg->position[2];
    rel_yaw_ = msg->position[3];
  }
}

void RosGimbal::enable_callback(const std_msgs::msg::Bool::SharedPtr msg)
{
  if (enabled_.exchange(msg->data) != msg->data) {
    tools::logger()->info("[RosGimbal] autoaim {}", msg->data ? "enabled" : "disabled");
  }
}

Eigen::Quaterniond RosGimbal::imu_at(std::chrono::steady_clock::time_point timestamp)
{
  if (!primed_) {
    tools::logger()->info("[RosGimbal] waiting for first {} ...", imu_topic_);
    queue_.pop(latest_);
    prev_ = latest_;
    primed_ = true;
    tools::logger()->info("[RosGimbal] imu stream ok");
  }

  // 只吃队列里已经到的样本，绝不阻塞（否则主循环会被 50 Hz 的 IMU 限速）
  while (!queue_.empty()) {
    prev_ = latest_;
    queue_.pop(latest_);
  }

  if (timestamp <= prev_.timestamp) return prev_.q;

  if (timestamp >= latest_.timestamp) {
    // 相机时间戳比最新 IMU 还新：用角速度短时外推，最多 20 ms
    const double dt = std::min(tools::delta_time(timestamp, latest_.timestamp), 0.02);
    Eigen::Quaterniond dq;
    dq.w() = 1.0;
    dq.vec() = 0.5 * latest_.w * dt;
    return (latest_.q * dq).normalized();
  }

  const double dt = tools::delta_time(latest_.timestamp, prev_.timestamp);
  if (dt <= 0.0) return latest_.q;
  const double k = tools::delta_time(timestamp, prev_.timestamp) / dt;
  return prev_.q.slerp(std::clamp(k, 0.0, 1.0), latest_.q).normalized();
}

void RosGimbal::send(io::Command command)
{
  // 开火沿：只在变化时发，(UInt8) 1 = 扣扳机
  const bool shoot_now = command.control && command.shoot;
  if (shoot_now != last_shoot_.load()) {
    example_interfaces::msg::UInt8 shoot_msg;
    shoot_msg.data = shoot_now ? 1 : 0;
    shoot_pub_->publish(shoot_msg);
    last_shoot_.store(shoot_now);
  }

  if (!enabled_.load() || !command.control) return;  // 不发布 → 固件超时后交还遥控器

  Eigen::Vector3d euler;
  double rel_pitch;
  double rel_yaw;
  std::chrono::steady_clock::time_point stamp;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    euler = vision_euler_;
    rel_pitch = rel_pitch_;
    rel_yaw = rel_yaw_;
    stamp = state_stamp_;
  }
  if (tools::delta_time(std::chrono::steady_clock::now(), stamp) > stale_timeout_) {
    if (first_send_logged_) {
      tools::logger()->warn("[RosGimbal] telemetry stale > {:.2f}s, skip sending", stale_timeout_);
    }
    return;
  }

  double target_pitch;
  double target_yaw;
  if (command_absolute_) {
    // 固件若改回绝对角(GYRO)模式，直接下发
    target_pitch = pitch_sign_ * command.pitch;
    target_yaw = yaw_sign_ * command.yaw;
  } else {
    // 当前固件 0x01 用的是编码器相对角：用"当前增量"做一次坐标变换
    //   rel_target = rel_now + sign * (cmd_abs - measured_abs)
    target_pitch = rel_pitch + pitch_sign_ * (command.pitch - euler[1]);
    target_yaw = rel_yaw + yaw_sign_ * tools::limit_rad(command.yaw - euler[0]);
  }

  sensor_msgs::msg::JointState msg;
  msg.header.stamp = this->now();
  msg.name = {"gimbal_pitch_joint", "gimbal_yaw_joint"};  // pp 节点按这两个名字取值
  msg.position = {target_pitch, target_yaw};
  cmd_pub_->publish(msg);

  if (!first_send_logged_) {
    first_send_logged_ = true;
    tools::logger()->info(
      "[RosGimbal] first cmd: pitch={:.4f} yaw={:.4f} (firmware frame), measured pitch={:.4f} "
      "yaw={:.4f}",
      target_pitch, target_yaw, euler[1], euler[0]);
  }
}

}  // namespace io
