# 交接说明（Handoff）

> 2026-12-13 复核：当前源码已回到 `GIMBAL_MOTOR_GYRO` 绝对角语义。
> USB pitch 不能把绝对角直接换算成编码器相对角后限幅，否则可能把正常目标夹到最低位置。
> 本文下面关于 ENCODE 的历史记录仅用于追溯，以当前源码和 `PROTOCOL_ALIGNMENT.md` 为准。

> 更新时间：2026-11-30 23:05
> 状态：**固件改动已提交、尚未烧录**；上位机（Jetson）侧已构建并完成底盘/云台 yaw 联调。

## 0. 一句话现状

通信协议已对齐并在实车验证（4 路遥测 50 Hz、CRC 100% 通过），底盘 WASD/QE 遥控与云台 yaw 控制均已跑通；
**云台 pitch 受固件标定限位影响只有 ~7.4° 可用行程**，已提交固件补丁把上位机云台路径改为编码器相对角限位，
**但还没烧录**，所以该修复尚未生效。

## 1. 环境与路径

| 项目 | 值 |
|---|---|
| 下位机仓库（Windows） | `E:\RM\sentry_ctrl` |
| Jetson | `paimiomio@192.168.5.157`（WiFi）/ `paimiomio@192.168.123.50`（有线，与雷达同网段） |
| 雷达 | Livox MID-360S，IP `192.168.123.20`，网口 `enP8p1s0` |
| Jetson 工作空间 | `~/ros_ws` |
| ROS | Humble / Ubuntu 22.04 / aarch64 |

`~/ros_ws/src` 下相关包：

```
pb2025_sentry_nav_kaiwu     导航（含 livox 子模块，已升级 1.2.6）
standard_robot_pp_ros2_kaiwu 0x5A 协议驱动（已打补丁，未提交）
pb_rm_interfaces            接口（拉取自 SMBU，未建 git）
auto_aim_interfaces         接口（拉取自 SMBU，未建 git）
sentry_robot_comm           备用 Python 桥（自写，未建 git）
sentry_robot_interfaces     备用消息包（自写，未建 git）
sentry_keyboard_teleop      键盘遥控 + 云台 jog（自写，未建 git）
```

## 2. 已完成

### 2.1 协议对齐（0x5A 帧族）

* 帧格式：`0x5A | len | id | CRC8 | timestamp(u32 ms) | data | CRC16`，`len = 4 + len(data)`，`total = len + 6`
* 实测 2400+ 帧 **CRC8/CRC16 100% 通过**；四类遥测 `0x02/0x03/0x08/0x0C` 各 50 Hz
* 关键坑①：`0x01` 的 `timestamp` **同时门控底盘与云台**，只控云台也必须非零，否则整帧被当心跳丢弃
* 关键坑②：云台目标坐标系是 `absolute_angle`（= IMU 角），不是 `0x0C` 的 `relative_angle`（固件原实现）
* 详见 `PROTOCOL_ALIGNMENT.md`

### 2.2 导航部署（`pb2025_sentry_nav_kaiwu`）

* 修正工作区布局（仓库从 `~/ros_ws` 根目录移入 `src/`）、补齐 7 个 submodule、rosdep 依赖装齐
* `colcon build` **15/15 通过**；冒烟测试 22 节点正常拉起
* `livox_ros_driver2` 由 1.1.0 升级到 **1.2.6**（MID-360S 的 dev_type=35 需要），配置改 `Mid360s` schema，`xfer_format: 4 → 1`
* 实车验证：`/livox/lidar` 20 Hz、`/cloud_registered` 20.9 Hz、`/terrain_map_ext` 20.5 Hz、`/obstacle_scan` 21.9 Hz
* ⚠️ livox 子模块内部有 2 个本地 commit（升级 + `DISTRO_ROS` 修复），父仓库状态 `M`，**未推送**

### 2.3 上位机驱动补丁（`standard_robot_pp_ros2_kaiwu`，未提交）

3 个文件、约 +84/−4：

1. **共用时间戳门控**：底盘或云台任一路有效即填非零 `timestamp`（原实现只在 `/cmd_vel` 新鲜时填）
2. **底盘超时**：`cmd_vel_timeout_ms`（默认 300 ms）无刷新 → 速度归零 + 时间戳置 0
3. **云台 NaN 保护**：未收到云台指令时发 NaN，固件据此释放云台给遥控器
4. 附带：`robot_description` 改为可选、新增 `use_gimbal_manager` 开关、`Find sof` 日志降 DEBUG

### 2.4 键盘遥控与云台 jog（`sentry_keyboard_teleop`）

* `keyboard_teleop`：WASD 平移 / QE 自转 / 空格急停 / ESC 退出，按住生效、松开 0.3 s 归零
* `gimbal_jog`：单轴 jog，`axis:=yaw|pitch`、`frame:=relative|absolute`、`delta`、`duration`
* 实测：
  * 底盘 `vx/vy` 指令 0.25 → 轮速反馈 ±0.22 m/s，四向正确；`wz` 0.6 → 反馈 0.618、yaw +18.8°
  * 云台 yaw `delta=+0.15 rad` → IMU yaw `-1.3056 → -1.1663 → -1.2936`（跨度 7.98°），pitch 保持 0.480

### 2.5 固件补丁（已提交 `cbc1bf8`，**未烧录**）

`application/gimbal_task.c`，USB 云台分支：

* 电机模式 `GIMBAL_MOTOR_GYRO` → `GIMBAL_MOTOR_ENCONDE`
* 目标 `absolute_angle_set + gimbal_absolute_angle_limit()` → `relative_angle_set = gimbal_cmd.*` + `gimbal_relative_angle_limit(..., 0.0f)`

目的：上位机云台目标与 `0x0C` 回传同坐标系（编码器相对角），并复用遥控器那条限位函数，
消除原实现把 IMU 角与编码器角混算 `bias_angle` 导致的窄窗口。

### 2.6 导航（实车，2026-12-01）

**修复了导致规划全部失败的三处叠加问题：**

1. **IMU 与点云不同源**：Livox 驱动的 `extrinsic_parameter` 只作用于点云，`/livox/imu` 仍是原始倾斜 60° 的雷达系
   （实测 accel `(-0.869, 0, 0.494)`，重力方向差 60°）。point_lio 按"IMU z 朝上"初始化，姿态必然算歪。
   → 新增 `imu_frame_rotator` 节点，把 IMU 按 `rpy=(0, 60°, 90°)` 旋到 base 系，发布 `/livox/imu_rotated`。
2. **重力向量是旧配置遗留**：`nav2_params.yaml` 里 `gravity = [0, 0.5305, -0.8384]`（为倾斜 IMU 标定）。
   `acos(0.8384)=33°`，正是观测到的 32° roll。→ 恢复为 `[0, 0, -9.81]`。
3. **重复栈导致 CPU 打满**：多次启动残留 3 套 `terrain_analysis`/`pointcloud_to_laserscan`/`joy_node`，
   load 28、消息丢弃、`/map` 只有 207 个已知栅格（地图全空）。→ 启动脚本统一清理后再拉栈。

**验证：**

```
odom -> base_footprint RPY = (-0.002, 0.007, 0.014)     // 三轴全平
map  -> base_footprint RPY = (-0.001, 0.005, 0.015)
/map 15.9 x 7.3 m, known=4401, free=4321
/obstacle_scan 720 beams / 122 valid, frame=base_footprint
global_costmap 1.67 Hz，lifecycle manager 2 个均 active
规划 (0.8, 0.0) SUCCEEDED (3.7 ms)
实车导航 0.5 m 目标：status=4 SUCCEEDED，实际位移 0.360 m，峰值 0.168 m/s（约 2.5 s）
```

**启动脚本**：`~/start_nav.sh`（已 hardened 清理逻辑）

```bash
bash ~/start_nav.sh          # 只起栈
bash ~/start_nav.sh rviz     # 同时开 RViz（需在 Jetson 桌面）
```

RViz 里 Fixed Frame 设为 `map`，用 **2D Goal Pose** 点目标；目标必须在已建图区域内，否则报
`Goal Coordinates were outside map bounds`。

### 2.7 上位机触发小陀螺（底盘自转 + 云台独立）

**固件**（已烧录，DAP-Link，`Verified OK`）

- `robot_comm.c/h`：新增 `robot_comm_get_mode_request()`，从 `0x01` 的 `tracking` 字节取模式请求
  （该字段原先只在结构体里定义，**全工程从未读取**），带 `ROBOT_COMM_CMD_TIMEOUT_MS` 超时。
  约定：`0` = 无请求，`2` = 底盘自转。
- `chassis_behaviour.c`：`chassis_jetson_control()` 末尾注入自转 ——
  `JETSON_SPIN_SPEED 0.4f` rad/s、`JETSON_SPIN_SOFT_START_MS 1200`，`wz = 0.4 × progress²`；
  `vx/vy` 仍取导航速度，云台控制完全不受影响。
- 关键语义：JETSON 模式的速度本来就按**云台系**解释（`chassis_task.c` 的 `R(-relative_yaw)`），
  云台不动时即等价世界系，因此自转**不会改变平移方向**；需要处理的只是"导航看到的朝向"（见 6.3）。

**驱动**：`packet_typedef.hpp` 的 `bool tracking` → `uint8_t tracking`；新增订阅 `/cmd_mode_request`
（`example_interfaces/UInt8`），TX 时写入 `tracking` 字节。

**实测**（请求 0.4 rad/s）：

```
基线 tracking=0      wz = 0.000
tracking=2           wz 0 → 0.427，稳定 0.413
tracking=0           wz 归零
```

用法：`ros2 topic pub --once /cmd_mode_request example_interfaces/msg/UInt8 "{data: 2}"`（发 0 停止）。

**副作用 / 限制**

- 本次烧录是全量编译，把之前已提交但**未烧录**的云台 ENCODE 补丁（`cbc1bf8`）一并带入：
  云台现在按编码器相对角控制（与遥控器一致），需要重新验证行程与方向。
- 云台若在导航中被遥控器/自瞄转动，导航的虚拟朝向也会跟着转（由 `R(-relative_yaw)` 语义决定）。

### 2.8 经典小陀螺（`CHASSIS_AUTO_SPIN`）接入上位机

在 2.7 的注入式自转之外，又给固件自带的经典小陀螺加了一个上位机入口。

**固件**

- `chassis_behaviour.c`「`chassis_behaviour_mode_set()`」：`tracking == 3` 且遥控器离线时
  → `chassis_behaviour_mode = CHASSIS_AUTO_SPIN`（云台由云台任务独立控制）。
- `chassis_behaviour.c`「`chassis_auto_spin_control()`」：平移速度改为**优先取 USB** 的
  `vx/vy`（无有效指令时回退遥控器），这样小陀螺下导航仍可平移。
- 自转速度沿用原宏：`AUTO_SPIN_SPEED_TARGET 9.5f`（1.2 s 立方软启动）。
- `gimbal_behaviour.c`：`tracking == 3` 且遥控器离线时强制 `GIMBAL_RELATIVE_ANGLE`，
  避免云台落进 `GIMBAL_ZERO_FORCE`（无扭矩、被底盘拖着转）。

**注入式自转（mode 2）**：`JETSON_SPIN_SPEED` 由 0.4 → **8.0f**（实测轮速 8.06 rad/s）。

**上位机节点**（`sentry_robot_comm`）

| 节点 | 作用 |
|---|---|
| `nav_spin_trigger` | `/cmd_vel` 有速度 >0.05 m/s 持续 0.5 s → 发模式请求；停 2 s → 关 |
| `nav_yaw_offset` | 自转期间累积点云里程计 yaw 并取反，冻结导航看到的朝向 |
| `gimbal_hold` | 自转期间按 `chassis = imu ± joint` 反算相对角，试图让云台钉住世界朝向 |
| `gimbal_spin` | （早期方案）让云台按固定速率转，已不再使用 |

**踩坑记录（重要）**

1. **云台指令被判无效**：固件 `parse_command` 要求 `pitch` 与 `yaw` **同时有效**才接受整条云台指令。
   上位机只发 `gimbal_yaw_joint` 时 pitch 为 NaN → 整条丢弃。节点必须两个关节都发。
2. **`GIMBAL_ABSOLUTE_ANGLE`（GYRO）会让固件启动挂死**：实测烧录后 USB 不再枚举
   （`device descriptor read error -110`），芯片停在异常状态。已回滚，目前只用 ENCODE。
3. **`gimbal_hold` 的符号约定尚未标定**：`世界角 = 底盘 + 关节` 还是 `− 关节` 未确认，
   两个符号都会正反馈发散。下一步需做静态标定（底盘不动、发已知 +5° 相对角，看 Δimu/Δjoint 方向）。

## 3. 未完成 / 待办

| # | 任务 | 说明 |
|---|---|---|
| 1 | ~~烧录固件~~ **已烧录** | 2026-12-01 用 Keil CLI 全量编译 + OpenOCD(DAP-Link) 烧录 `Verified OK`；本次包含云台 ENCODE 补丁与小陀螺注入 |
| 2 | 烧录后验证 pitch 行程 | `gimbal_jog -p axis:=pitch -p delta:=0.15`；若行程变大则说明窄窗口来自 absolute 混算；若仍被夹在 ~0.347/0.477，则需用遥控器重跑云台校准 |
| 3 | 云台安全前置 | 当前 pitch ≈ **-0.497**，已在标定窗口（0.347~0.477）之外。烧录/切上位机控制前**先用遥控器把 pitch 摆回窗口内**，否则第一帧会把目标夹回边界，云台可能瞬间跳 ~50° |
| 4 | 接入视觉自瞄 | `sp_vision_25` 改为 ROS 2 节点（见 `doc/link_test/ROS2改造方案.md`），订阅 `/serial/imu`、`/serial/gimbal_joint_state`，发布 `/cmd_gimbal_joint`、`/cmd_shoot` |
| 5 | 导航实车化 | 地图与先验点云仍缺（README 的 FlowUs `rmul_2024.yaml/.pcd`）；TF 仍靠临时 static_transform 桩，需接底盘 `standard_robot_pp_ros2`（`gimbal_manager` 目前关闭） |
| 6 | 新包上云 | `sentry_robot_comm` / `sentry_robot_interfaces` / `sentry_keyboard_teleop` **没有 git 远端**，尚未推送，待定归属仓库 |
| 7 | 导航仓库收尾 | livox 子模块的两个本地 commit 需要推送/落地，或改为跟踪 upstream tag，否则父仓库 submodule 指针不可复现 |

## 4. 常用命令

```bash
# 环境
source /opt/ros/humble/setup.bash
source ~/ros_ws/install/setup.bash

# 驱动（当前跑法，云台管理器关闭）
ros2 launch standard_robot_pp_ros2 standard_robot_pp_ros2.launch.py use_gimbal_manager:=False

# 键盘遥控（需要真终端；遥控器必须先关闭，固件才切 CHASSIS_JETSON）
ros2 run sentry_keyboard_teleop keyboard_teleop
ros2 run sentry_keyboard_teleop keyboard_teleop --ros-args -p linear_speed:=0.4 -p yaw_speed:=0.8

# 云台 jog
ros2 run sentry_keyboard_teleop gimbal_jog --ros-args -p axis:=yaw   -p delta:=0.15
ros2 run sentry_keyboard_teleop gimbal_jog --ros-args -p axis:=pitch -p delta:=-0.15 -p frame:=relative

# 构建
cd ~/ros_ws && colcon build --symlink-install
```

## 5. 已知限制与坑

* **无指令 ACK**：固件不回应控制帧，底盘/云台是否接受只能靠回读（电机反馈、IMU）判断。
* **遥控器优先级**：遥控器在线时底盘不会进入 `CHASSIS_JETSON`，上位机底盘指令被忽略；云台同样会被遥控器接管。
* **云台刷新率**：`gimbal_cmd_timeout_ms`（驱动默认 300 ms）内必须持续刷新（建议 20 Hz），否则驱动回填 NaN。
* **串口独占**：`standard_robot_pp_ros2` 与 `sentry_robot_comm` 不能同时跑，二者都抢 `/dev/ttyACM0`。
* **`ros2 daemon` 缓存**：强杀节点后 `ros2 lifecycle get` 会假报 `Node not found`，需 `ros2 daemon stop`。
* **/dev/shm 残留**：多轮强杀会留下 `fastrtps_*` 锁，导致 `open_and_lock_file failed`，清理 `/dev/shm/fastrtps_*` 即可。
* **重复栈（导航必踩）**：`pkill -f <launch名>` 只杀 launch 进程，其子节点（`terrain_analysis`、`pointcloud_to_laserscan`、
  `joy_node` 等）会残留。多套栈并存时 CPU 打满、消息被丢、`/map` 只剩几百个栅格、规划全部 `ABORTED`。
  启动前确认 `pgrep -cf pointcloud_to_laserscan` 为 1；`~/start_nav.sh` 已用 `pkill -f ~/ros_ws/install` 兜底清理。
* **导航目标必须在已建图区域内**，否则规划器报 `Goal Coordinates were outside map bounds` 并中止。
* **usbmon 未编译**：该 Jetson 内核没有 `/sys/kernel/debug/usb/usbmon`，无法旁路抓 USB，发送侧只能靠“构造 + 独立 CRC 复算 + 回解析”。
* **小速度带不动车**：0.15~0.25 rad/s 的底盘转速落在静摩擦/死区内，实测需要 ≥0.5 rad/s 才有明显动作。
* 早期 `cat /dev/ttyACM0` 只能读到几十字节是 **canonical 模式**截断，验证串口必须 `stty raw`。

## 6. 仓库与提交状态

| 仓库 | 状态 |
|---|---|
| `sentry_ctrl`（下位机） | 已推送：`cbc1bf8` 固件补丁、`256130f` 链路测试、`ae0873c`/`ef11a8d` 交接文档、本次导航章节 |
| `standard_robot_pp_ros2_kaiwu`（Jetson） | 已推送：`b3fe614` 驱动补丁、`feceb3a` 配套包、`0ca07d0` 新增 `imu_frame_rotator` |
| `pb2025_sentry_nav_kaiwu`（Jetson） | 已推送：`2f70392`（IMU 帧对齐 + point_lio 重力修正 + Mid360s 配置 + 速度上限）；**livox 子模块指针仍未推送**（见 6.1） |
| `sentry_robot_comm` / `sentry_robot_interfaces` / `sentry_keyboard_teleop` | 已随驱动仓库上传到 `companion_packages/`；Jetson 上 `~/ros_ws/src` 的副本仍在使用（colcon 实际构建的是这份） |

### 6.1 关于导航仓库的收尾

`pb2025_sentry_nav_kaiwu` 里 `livox_ros_driver2` 子模块被升级到 upstream `1.2.6` 并在子模块内产生了 **2 个本地 commit**（升级 + `DISTRO_ROS` 修复），
这两个 commit 只存在于 Jetson 本地，父仓库的 submodule 指针无法被其他人复现（本次推送已排除该指针）。
MID-360S 必须用驱动 ≥1.2.6，否则设备类型 35 不被识别、点云不来。收尾方式二选一：

1. 把 `.gitmodules` 的 url 改为 upstream `Livox-SDK/livox_ros_driver2`，父仓库指针指向 tag `1.2.6`，
   `DISTRO_ROS` 修复以 patch 形式放进 `doc/`（或在构建时加 `--cmake-args -DDISTRO_ROS=humble`）；
2. 或者 fork 一份 `livox_ros_driver2` 到团队组织下，推送这两个 commit 后再更新父仓库指针。

在收尾之前，别人 clone 这个仓库后需要手动把 `livox_ros_driver2` 升级到 1.2.6 才能收点云。

### 6.2 待补充至待办（导航相关）

* 提供固定地图：`map/reality/*.yaml` 与 `pcd/reality/*.pcd`（README 的 FlowUs 链接），否则只能 SLAM 模式。
* `point_lio` 日志偶发 `imu loop back, clear deque`（IMU 时间戳回退），连续跑车前建议排查。
* `pb_teleop_twist_joy` / `joy_node` 与导航栈一起启动会额外占 CPU（Jetson 6 核，实测 load 18~20），可按需关掉。


