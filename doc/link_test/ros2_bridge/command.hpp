#ifndef IO__COMMAND_HPP
#define IO__COMMAND_HPP

#include <string>
#include <vector>

namespace io
{
// 从 io/cboard.hpp 挪过来，供 CBoard（CAN 后端）与 RosGimbal（ROS 2 后端）共用
enum Mode
{
  idle,
  auto_aim,
  small_buff,
  big_buff,
  outpost
};

const std::vector<std::string> MODES = {"idle", "auto_aim", "small_buff", "big_buff", "outpost"};

// 哨兵专有
enum ShootMode
{
  left_shoot,
  right_shoot,
  both_shoot
};

const std::vector<std::string> SHOOT_MODES = {"left_shoot", "right_shoot", "both_shoot"};

struct Command
{
  bool control;
  bool shoot;
  double yaw;
  double pitch;
  double horizon_distance = 0;  //无人机专有
};

}  // namespace io

#endif  // IO__COMMAND_HPP
