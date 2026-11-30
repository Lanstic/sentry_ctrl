# 路线 A：自瞄改成 ROS 2 节点（改动清单 + 代码）

> 目标：`sp_vision_25` 不再直连 CAN / 串口，改为通过 `standard_robot_pp_ros2` 的 ROS 2 话题与
> `sentry_ctrl` 交换数据。**下位机（STM32）一行都不用改、不用重新烧录。**
>
> 仓库：`/home/paimiomio/sp_vision_25`（下称 `$V`）
> 配套文件：`doc/link_test/ros2_bridge/`（可直接覆盖/复制）

---

## 0. 改动总览

| 文件 | 动作 | 说明 |
|---|---|---|
| `io/command.hpp` | **替换** | 把 `Mode` / `ShootMode` / `MODES` / `SHOOT_MODES` 从 `cboard.hpp` 挪进来，供两个后端共用 |
| `io/cboard.hpp` | **替换** | 只删掉上面那几行枚举定义，其余不动（CAN 后端仍可用） |
| `io/ros_gimbal.hpp` | **新增** | `io::RosGimbal` 声明，接口与 `io::CBoard` 对齐 |
| `io/ros_gimbal.cpp` | **新增** | 订阅 `/serial/imu`、`/serial/gimbal_joint_state`；发布 `/cmd_gimbal_joint`、`/cmd_shoot` |
| `src/sentry.cpp` | **替换** | `io::CBoard cboard` → `io::RosGimbal gimbal`；去掉 `io::ROS2` |
| `io/CMakeLists.txt` | **改 1 段** | `ros_gimbal.cpp` 只要求 rclcpp/sensor_msgs，不再被 `sp_msgs` 卡住 |
| `CMakeLists.txt` | **改 1 段** | `sentry` 目标门控去掉 `sp_msgs`；新增 `ros_gimbal_test` 目标 |
| `configs/sentry.yaml` | **追加 1 段** | 弹速、话题名、符号、超时 |
| `tests/ros_gimbal_test.cpp` | **新增（可选）** | 不加载相机/模型的纯链路自测程序 |

改完 `git status` 应该正好是这 8 个文件（`configs/sentry.yaml` 原本已有本地改动，注意别 checkout 掉）。

---

## 1. 数据怎么映射

| 视觉侧原来（CAN） | 现在（ROS 2） | 说明 |
|---|---|---|
| `CBoard::imu_at(t)` ← 0x01 四元数 | `/serial/imu`（`sensor_msgs/Imu`） | 50 Hz；相机 100+ fps，队列取空时用角速度短时外推 |
| `cboard.bullet_speed` ← 0x110 | **yaml 常量** | 0x5A 遥测里没有弹速字段 |
| `cboard.shoot_mode` ← 0x110 | **yaml 常量** | 固件没有左右枪管概念，固定 `left_shoot` 即可 |
| `cboard.mode` ← 0x110 | 固定 `auto_aim` | 固件不回传工作模式 |
| `cboard.send(cmd)` → 0xff | `/cmd_gimbal_joint` + `/cmd_shoot` | 见下面的"语义坑" |

**语义坑（重要）**：pp 节点把 `/cmd_gimbal_joint` 里的 `gimbal_pitch_joint / gimbal_yaw_joint`
写进 `0x01.gimbal`，而当前固件把它们当**编码器相对角**（`GIMBAL_MOTOR_ENCONDE`）用；
而 `/serial/gimbal_joint_state` 里同名的两个字段其实是 **IMU 绝对角**，`*_odom_joint` 才是编码器角。

所以 `RosGimbal::send()` 里做了一次坐标变换：

```
rel_target = rel_now + sign × (cmd_abs − imu_abs)
```

这样视觉照旧输出世界系绝对角，无论底盘怎么转都能对上。
等以后固件改回绝对角（GYRO）模式，把 yaml 里 `gimbal_cmd_frame_absolute: true` 即可，代码不用动。

---

## 2. 逐文件修改

### 2.1 `io/command.hpp`（整文件替换）

```cpp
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
```

（现成文件：`doc/link_test/ros2_bridge/command.hpp`）

### 2.2 `io/cboard.hpp`（整文件替换，只删枚举）

删掉原来的：

```cpp
enum Mode { idle, auto_aim, small_buff, big_buff, outpost };
const std::vector<std::string> MODES = {...};

// 哨兵专有
enum ShootMode { left_shoot, right_shoot, both_shoot };
const std::vector<std::string> SHOOT_MODES = {...};
```

其余保持不变（它已经 `#include "io/command.hpp"`，所以 `CBoard`、`aimer.hpp`、`mt_standard.cpp`
里所有 `io::Mode` / `io::ShootMode` / `io::MODES` 的用法都不用改）。
现成文件：`doc/link_test/ros2_bridge/cboard.hpp`。

```bash
diff -u ~/sp_vision_25/io/cboard.hpp doc/link_test/ros2_bridge/cboard.hpp   # 应当只有"删除枚举"这一处差异
```

### 2.3 `io/ros_gimbal.hpp`（新增）

见 `doc/link_test/ros2_bridge/ros_gimbal.hpp`，要点：

- 继承 `rclcpp::Node`，节点名 `sp_vision_gimbal`；
- 用 `SingleThreadedExecutor` + 独立 spin 线程，**不碰** `io::ROS2`（避免重复 `rclcpp::init`）；
- 对外成员和 `CBoard` 一致：`bullet_speed` / `mode` / `shoot_mode` / `ft_angle` / `imu_at()` / `send()`；
- 内部缓存：IMU 队列（插值+外推）、`vision_euler_`（视觉系角）、`rel_pitch_/rel_yaw_`（编码器角）。

### 2.4 `io/ros_gimbal.cpp`（新增）

见 `doc/link_test/ros2_bridge/ros_gimbal.cpp`，三块逻辑：

1. **`imu_callback`**：四元数合法性检查 → 入队（带角速度）→ 更新 `vision_euler_`。
2. **`imu_at(t)`**：不吃阻塞 pop。队列里有多少吃多少，时间戳夹在 `prev_`/`latest_` 之间就 slerp，
   比 `latest_` 还新就用角速度外推（上限 20 ms）。**这样 50 Hz 的 IMU 不会把主循环拖到 50 Hz。**
3. **`send(cmd)`**：
   - `cmd.shoot` 变化时发 `/cmd_shoot`（边沿触发）；
   - `cmd.control == false` 或自动瞄准被关掉 → **不发布**，让固件 200/500 ms 超时后交还遥控器；
   - 遥测超过 `telemetry_timeout` 未更新 → 不发（防止拿旧角度乱指）。

### 2.5 `src/sentry.cpp`（整文件替换）

改动只有 5 处（其余逻辑原样）：

```diff
-#include "io/cboard.hpp"
-#include "io/ros2/publish2nav.hpp"
-#include "io/ros2/ros2.hpp"
+#include "io/ros_gimbal.hpp"

-  io::ROS2 ros2;
-  io::CBoard cboard(config_path);
+  io::RosGimbal gimbal(config_path);

-    Eigen::Quaterniond q = cboard.imu_at(timestamp - 1ms);
+    Eigen::Quaterniond q = gimbal.imu_at(timestamp - 1ms);

-    decider.get_invincible_armor(ros2.subscribe_enemy_status());
+    decider.get_invincible_armor({});          // 本车没有 enemy_status 发布者

-      command = aimer.aim(targets, timestamp, cboard.bullet_speed, cboard.shoot_mode);
+      command = aimer.aim(targets, timestamp, gimbal.bullet_speed, gimbal.shoot_mode);

-    cboard.send(command);
+    gimbal.send(command);

-    /// ROS2通信
-    Eigen::Vector4d target_info = decider.get_target_info(armors, targets);
-
-    ros2.publish(target_info);
+    // auto_aim_target_pos 全工作空间无订阅者，暂时去掉
```

现成文件：`doc/link_test/ros2_bridge/sentry.cpp`。

> 为什么干脆去掉 `io::ROS2`：它 `#include` 了 `subscribe2nav.hpp`，硬依赖 `sp_msgs` 包，
> 而这台机器根本没装 `sp_msgs`——这正是 `sentry` 目标一直没被编译出来的原因。
> `sp_msgs` 的两个话题（`enemy_status` / `autoaim_target`）在全工作空间里**没有任何发布者**，
> 去掉不影响功能。以后真要用，在 `RosGimbal` 里加一个 `std_msgs::String` 发布即可。

### 2.6 `io/CMakeLists.txt`（在文件末尾**追加**一段，不要动原有内容）

> 为什么单独建一个 `io_ros_gimbal` 库：如果把 rclcpp 直接 `ament_target_dependencies` 到 `io` 上，
> `rclcpp_LIBRARIES` 里的裸名 `fastcdr` 会顺着 `io` 的 interface 传到 `auto_aim`/`auto_buff`，
> CMake 在 generate 阶段报 `Target "fastcdr" not found`（本机实测）。
> 单独建库、只被可执行文件链接，就完全绕开这个坑。

```cmake
################## RosGimbal（自瞄 <-> 下位机，仅 ROS 2）##################
find_package(ament_cmake QUIET)
find_package(rclcpp QUIET)
find_package(sensor_msgs QUIET)
find_package(example_interfaces QUIET)
if(rclcpp_FOUND AND sensor_msgs_FOUND AND example_interfaces_FOUND)
    message(STATUS "ROS2 found: building io_ros_gimbal")
    add_library(io_ros_gimbal STATIC ros_gimbal.cpp)
    ament_target_dependencies(io_ros_gimbal rclcpp std_msgs sensor_msgs example_interfaces)
else()
    message(WARNING "ROS2 (rclcpp/sensor_msgs) not found, skipping io_ros_gimbal.")
endif()
```

### 2.7 顶层 `CMakeLists.txt`（改 ROS 门控那一段）

```cmake
# 检查 ROS 环境
find_package(ament_cmake QUIET)
find_package(rclcpp QUIET)
find_package(std_msgs QUIET)
find_package(rosidl_typesupport_cpp QUIET)
find_package(sp_msgs QUIET)
find_package(sensor_msgs QUIET)          # 新增
find_package(example_interfaces QUIET)   # 新增

# 只要 ROS 2 可用就编译 sentry（RosGimbal 不依赖 sp_msgs）
if(ament_cmake_FOUND AND rclcpp_FOUND AND std_msgs_FOUND AND rosidl_typesupport_cpp_FOUND
   AND sensor_msgs_FOUND AND example_interfaces_FOUND)
    add_executable(sentry src/sentry.cpp)
    add_executable(sentry_bp src/sentry_bp.cpp)
    add_executable(sentry_debug src/sentry_debug.cpp)
    add_executable(sentry_multithread src/sentry_multithread.cpp)
    add_executable(ros_gimbal_test tests/ros_gimbal_test.cpp)   # 新增

    # 原有几行 link 保持不变，只把 sentry 那行末尾加上 io_ros_gimbal
    target_link_libraries(sentry ${OpenCV_LIBS} fmt::fmt yaml-cpp auto_aim omniperception tools io io_ros_gimbal)
    target_link_libraries(sentry_bp ${OpenCV_LIBS} fmt::fmt yaml-cpp auto_aim omniperception tools io)
    target_link_libraries(sentry_debug ${OpenCV_LIBS} fmt::fmt yaml-cpp auto_aim omniperception tools io)
    target_link_libraries(sentry_multithread ${OpenCV_LIBS} fmt::fmt yaml-cpp auto_aim omniperception tools io)
    target_link_libraries(ros_gimbal_test ${OpenCV_LIBS} fmt::fmt yaml-cpp tools io io_ros_gimbal)   # 新增

    # 这几个测试还用 sp_msgs，单独门控
    if(sp_msgs_FOUND)
        add_executable(publish_test tests/publish_test.cpp)
        add_executable(subscribe_test tests/subscribe_test.cpp)
        add_executable(topic_loop_test tests/topic_loop_test.cpp)
        target_link_libraries(publish_test ${OpenCV_LIBS} fmt::fmt tools io auto_aim)
        target_link_libraries(subscribe_test ${OpenCV_LIBS} fmt::fmt tools io)
        target_link_libraries(topic_loop_test ${OpenCV_LIBS} fmt::fmt tools io)
    endif()
endif()
```

### 2.8 `configs/sentry.yaml`（追加一段）

```yaml
#####-----ROS2 上下位机链路 (sentry_ctrl / standard_robot_pp_ros2)-----#####
bullet_speed: 15.0                 # 0x5A 遥测没有弹速，先用常量
gimbal_cmd_frame_absolute: false   # false = 按当前固件的"编码器相对角"解释指令
pitch_sign: 1.0                    # 方向反了就把对应项改成 -1
yaw_sign: 1.0
imu_topic: "/serial/imu"
joint_state_topic: "/serial/gimbal_joint_state"
gimbal_cmd_topic: "/cmd_gimbal_joint"
shoot_cmd_topic: "/cmd_shoot"
autoaim_enable_topic: ""           # 空 = 一直使能；填 "/autoaim_enable" 时按 std_msgs/Bool 开关
telemetry_timeout: 0.3             # 遥测超过 0.3 s 没更新就停发指令
```

### 2.9 `tests/ros_gimbal_test.cpp`（可选，强烈建议先跑它）

见 `doc/link_test/ros2_bridge/ros_gimbal_test.cpp`：不加载相机/YOLO，只做
"读 IMU → 算正弦指令 → `send()`"，用来证明桥接层通了。

---

## 3. 上机步骤

```bash
# 1) 本地把文件推上去（PowerShell，会提示输密码）
scp .\doc\link_test\ros2_bridge\ros_gimbal.hpp  paimiomio@192.168.5.157:~/sp_vision_25/io/
scp .\doc\link_test\ros2_bridge\ros_gimbal.cpp  paimiomio@192.168.5.157:~/sp_vision_25/io/
scp .\doc\link_test\ros2_bridge\command.hpp     paimiomio@192.168.5.157:~/sp_vision_25/io/
scp .\doc\link_test\ros2_bridge\cboard.hpp      paimiomio@192.168.5.157:~/sp_vision_25/io/
scp .\doc\link_test\ros2_bridge\sentry.cpp      paimiomio@192.168.5.157:~/sp_vision_25/src/
scp .\doc\link_test\ros2_bridge\ros_gimbal_test.cpp paimiomio@192.168.5.157:~/sp_vision_25/tests/

# 2) 两个 CMakeLists 与 yaml 按 2.6 / 2.7 / 2.8 手工改
vim ~/sp_vision_25/io/CMakeLists.txt
vim ~/sp_vision_25/CMakeLists.txt
vim ~/sp_vision_25/configs/sentry.yaml

# 3) 重新 configure + 只编这两个目标
cd ~/sp_vision_25
source /opt/ros/humble/setup.bash
cmake -S . -B build
cmake --build build -j4 --target ros_gimbal_test
cmake --build build -j4 --target sentry
```

> `cmake -S . -B build` 必须重跑一次，否则缓存里还是"没找到 sp_msgs 就跳过 ROS"的旧结果。
> 如果报找不到 `sensor_msgs` / `example_interfaces`：
> `sudo apt install ros-humble-sensor-msgs ros-humble-example-interfaces`。

---

## 4. 联调验证（按顺序）

```bash
# 0) 前置：pp 节点必须在跑，且遥测正常
ros2 topic hz /serial/imu                    # 期望 ~50 Hz
ros2 topic echo /serial/gimbal_joint_state --once

# 1) 纯链路：云台应随 0.25 Hz 正弦小幅左右摆（幅值 0.05 rad ≈ 2.9°）
./build/ros_gimbal_test configs/sentry.yaml

# 另开一个终端看下行
ros2 topic echo /cmd_gimbal_joint            # 名字应是 gimbal_pitch_joint / gimbal_yaw_joint
ros2 topic hz /cmd_gimbal_joint              # 100 Hz 左右（由主循环决定）

# 2) 真机：关掉 nav/其他会发 /cmd_gimbal_joint 的节点后启动
./build/sentry configs/sentry.yaml
```

验收标准：

| 项 | 期望 |
|---|---|
| `ros_gimbal_test` 日志 | `imu yaw=` 随 `cmd yaw=` 一起动，方向一致 |
| 云台实物 | 跟着正弦摆动，不抖、不撞限位 |
| `Ctrl+C` 后 | ≤300 ms 云台交还遥控器，不保持最后指令 |
| 视觉假目标 | 瞄准误差收敛，pitch 方向若反了把 `pitch_sign` 改 `-1` |

---

## 4.1 这份方案已经实机验证过的部分

为避免动到真仓库，验证是在 Jetson 上复制的一份副本里做的（`/tmp/sim` + `/tmp/simbuild10`）：

| 项 | 结果 |
|---|---|
| `cmake -S . -B build`（按 2.6 / 2.7 的写法） | ✅ 通过，输出 `ROS2 found: building io_ros_gimbal` |
| 编译 `ros_gimbal_test`（连带 `tools`/`serial`/`io`） | ✅ 通过，产物 2.1 MB |
| 运行 `./ros_gimbal_test configs/sentry.yaml` | ✅ 拿到 `/serial/imu`（50 Hz），`[RosGimbal] imu stream ok`，能往 `/cmd_gimbal_joint` 发 |
| `src/sentry.cpp` / `io/cboard.cpp` / `aimer.cpp` 语法检查 | ✅ 无错误（`-fsyntax-only`） |

实测踩到的两个坑（**已经写进代码/说明里**）：

1. **`rclcpp::init` 必须早于 `Node` 构造**。第一版在构造函数体里 init，运行直接抛
   `failed to create guard condition: context argument is null`。现版本用 `RosInit` 基类解决。
2. **`ros_gimbal_test` 必须发"绝对目标"**，不能写 `cmd = imu + 幅值`。因为 `RosGimbal::send()`
   把绝对角换算成"相对角 + 误差"，`imu + 偏移` 经过这一步等价于**每个周期累加一次偏移**，
   云台会一直转（实测 4 rad/s）。正确写法：先记下初始姿态，再围绕它做正弦（代码里已改）。

真机上还要注意：**遥控器优先权**。固件里 `usb_gimbal_active` 要求
`gimbal_remote_forced_priority()` 为假，且最近 300 ms 没有摇杆/鼠标/键盘输入；
一旦有人在动遥控器（或模式开关处于 DOWN），USB 指令会被整段忽略 —— 现象就是
"日志显示在发指令，但云台纹丝不动"。联调前先把遥控器模式开关打离 DOWN、别碰摇杆。

---

## 5. 已知缺口（这次不解决，但要知道）

| 项 | 现状 | 影响 / 后续 |
|---|---|---|
| **弹速** | 0x5A 遥测没有该字段 | 先用 yaml 常量；要动态值得在固件 0x03/0x0C 里加字段 |
| **开火** | 固件 `parse_command()` 只解析 speed_vector 和 gimbal，`shoot.fire/fric_on` **完全没读** | `/cmd_shoot` 目前无效，开火仍归遥控器；要自瞄开火必须改固件 |
| **自动瞄准开关** | 固件不回传遥控器档位 | 现在只能"一直使能"或外部发 `/autoaim_enable`；正规做法是固件把档位塞进遥测 |
| **坐标系** | 指令按"相对编码器角"下发，用增量换算 | 若底盘高速自转，15 ms 的 0x02/0x0C 采样错位会带来约 0.07 rad 误差；固件把两者合进一包可消除 |
| **pp 节点命名反了** | `gimbal_*_joint` 装的是 IMU 绝对角，`*_odom_joint` 才是编码器角 | 本方案按实际值取，未改 pp 节点；以后接 TF/URDF 容易踩坑，建议统一 |
| **底盘** | `/cmd_vel` 仍要求 DBUS 丢失才接管（固件设计） | 台架验证底盘要拔接收机 |

---

## 6. 回滚

```bash
cd ~/sp_vision_25
git checkout -- io/command.hpp io/cboard.hpp src/sentry.cpp io/CMakeLists.txt CMakeLists.txt
rm -f io/ros_gimbal.hpp io/ros_gimbal.cpp tests/ros_gimbal_test.cpp
# configs/sentry.yaml 里只删掉新增的那一段（该文件本来就有本地改动，别整文件 checkout）
cmake -S . -B build && cmake --build build -j4 --target sentry
```
