# 上下位机通讯协议对齐说明（0x5A 帧族）

> 本文档为**已实测验证**的上下位机联调结论（Jetson ↔ STM32 `sentry_ctrl`，USB CDC）。
> 固件侧实现见 `application/robot_comm.c`，上位机侧实现见 ROS 2 包
> `sentry_robot_comm`（`~/ros_ws/src/sentry_robot_comm`）。

## 0. 结论摘要

| 项目 | 状态 |
|---|---|
| 下位机 → 上位机 4 类遥测 | ✅ 实测 4×50 Hz，CRC8/CRC16 **100% 通过** |
| 上位机 → 下位机 `0x01` 控制帧 | ✅ 已实现，帧长/CRC/字段偏移与固件解析器逐字节对齐 |
| 固件是否需要改动 | ❌ 不需要（协议实现正确，仅上位机侧此前缺失） |

## 1. 帧格式

```text
0x5A | len | id | CRC8 | timestamp (uint32, ms) | data (len-4 B) | CRC16 (uint16)
```

* `len = 4 + len(data)`，`total = 4 + len + 2`
* CRC8：覆盖 `sof/len/id` 三字节，初值 `0xFF`
* CRC16：覆盖 `sof … data` 末尾（即 `total-2` 字节），初值 `0xFFFF`
* 两者均**小端**存放（CRC16 低字节在前）
* CRC 查表来自 `components/support/CRC8_CRC16.c`，**必须用同一张表**
  （CRC8 表首项 `0x00,0x5E,0xBC…`；CRC16 表首项 `0x0000,0x1189,0x2312…`）

## 2. 包 ID 与长度（与固件 `static_assert` 一致）

| ID | 方向 | 内容 | data | len | total | 周期 |
|---|---|---:|---:|---:|---:|---:|
| `0x01` | 上位→下位 | 控制包 | 39 | 43 | 49 | 上位机 20 Hz |
| `0x02` | 下位→上位 | IMU 欧拉角 + 三轴角速度 | 24 | 28 | 34 | 20 ms |
| `0x03` | 下位→上位 | 机构类型 + 在线状态 | 3 | 7 | 13 | 20 ms |
| `0x08` | 下位→上位 | 底盘实测 vx/vy/wz | 12 | 16 | 22 | 20 ms |
| `0x0C` | 下位→上位 | 云台关节 pitch/yaw | 8 | 12 | 18 | 20 ms |

本分支对四轮对角布置的全向轮底盘，在发送 `0x08` 时将内部平移分量乘以 √2，输出底盘系 m/s。角速度仍沿用原值，单位 rad/s。上位机使用此版本的反馈时不得重复放大。包格式、时间戳和内部控制量保持原样。参见[轮速遥测复核](doc/wheel_telemetry.md)。

四类遥测按 `0x02 → 0x03 → 0x08 → 0x0C` 轮转，每 5 ms 一帧。

## 3. 字段偏移

### 3.1 上位机发送 `0x01`（49 B）

| 偏移 | 字段 | 类型 | 说明 |
|---:|---|---|---|
| 0–1 | `0x5A` / `len=43` | u8×2 | |
| 2 | `id = 0x01` | u8 | |
| 3 | CRC8 | u8 | |
| 4–7 | `timestamp` | u32 | **0 = 心跳，不接管底盘** |
| 8–19 | `vx, vy, wz` | f32×3 | m/s、m/s、rad/s，限幅 ±5 / ±5 / ±20 |
| 20–35 | `chassis.roll/pitch/yaw/leg_lenth` | f32×4 | 当前上位机填 0 |
| 36–43 | `gimbal.pitch / gimbal.yaw` | f32×2 | **NaN = 不接管云台**（固件用 `value==value` 判有效） |
| 44 | `shoot.fire` | u8 | |
| 45 | `shoot.fric_on` | u8 | |
| 46 | `tracking` | u8 | 视觉跟踪状态 |
| 47–48 | CRC16 | u16 | 小端 |

实测样例（`vx=0.1, wz=0.5, 云台 NaN, ts=123456`）：

```text
5a2b017f 40e20100 cdcccc3d 00000000 0000003f 00000000000000000000000000000000
0000c07f 0000c07f 00 00 00 a15e
└ CRC8=0x7F                                        └ CRC16=0x5EA1 (LE: a1 5e)
```

### 3.2 下位机回传

| ID | 偏移 4–7 | 偏移 8 起 |
|---|---|---|
| `0x02` | ts | `yaw, pitch, roll, yaw_vel, pitch_vel, roll_vel`（rad, rad/s） |
| `0x03` | ts | `type: u16`, `state: u8`（bit0 底盘 / bit1 云台 / bit2 发射） |
| `0x08` | ts | `vx, vy, wz`（f32×3） |
| `0x0C` | ts | `pitch, yaw`（f32×2，**pitch 在前**） |

## 4. 安全语义（固件实现，上位机必须遵守）

* 指令 `timestamp == 0` → 仅心跳，不刷新底盘/云台目标。
* 有效指令超过 **200 ms** 未刷新（`ROBOT_COMM_CMD_TIMEOUT_MS`）→ 自动失效。
* 云台指令超过 **500 ms** 未刷新（`ROBOT_COMM_GIMBAL_CMD_TIMEOUT_MS`）→ 失效。
* `vx/vy` 超出 ±5、`wz` 超出 ±20、或任一值为 NaN → 整帧丢弃。
* 遥控器有云台输入时立即接管，并保持 300 ms 优先权。
* 上位机侧 `/cmd_vel` 超过 **300 ms**（`cmd_vel_timeout_ms`）未刷新 → 发送 `ts=0` 零速度心跳。

## 5. 实测结果（Jetson + 实车）

```text
rx=7001 [imu=1751 info=1750 motion=1750 joint=1750] crc8_err=0 crc16_err=0 len_err=0 tx=700 tx_fail=0
/serial/imu                 49.996 Hz
/serial/robot_state_info    50.002 Hz
/serial/robot_motion        49.999 Hz
/serial/gimbal_joint_state  50.009 Hz
```

样例解码值：`imu yaw=-1.860 pitch=0.485 roll=0.017`、`type=73(0x49) state=7`、
`vx=vy=wz=0`、`joint pitch=0.574 yaw=0.002`。

## 6. 上位机使用

```bash
source /opt/ros/humble/setup.bash
source ~/ros_ws/install/setup.bash
ros2 launch sentry_robot_comm sentry_robot_comm.launch.py
```

话题：`/serial/imu`、`/serial/robot_state_info`、`/serial/robot_motion`、
`/serial/gimbal_joint_state`；订阅 `/cmd_vel`（`use_gimbal:=true` 时另订阅
`/serial/gimbal_target`，`x=pitch, y=yaw`）。

## 7. 待办 / 限制

* 协议无指令 ACK：底盘运动需人工在架空状态下低速验证，暂无法自动回读确认。
* 若后续改用 `standard_robot_pp_ros2`（`0xA5` 帧族 + `pb_rm_interfaces`），
  需把帧头与 ID 映射改回标准，或将固件对齐到 `0xA5`；本仓库的上位机实现与
  `pb_rm_interfaces` 字段一一对应，替换成本低。
* 该 Jetson 内核未编 `usbmon`，无法在 USB 总线上旁路抓包；发送侧验证采用
  “构造 + 独立 CRC 复算 + 回解析”。

## 8. 云台控制约定（实测补充）

* **角度坐标系（已改）**：原实现把 `gimbal_cmd.yaw/pitch` 与 `absolute_angle`（INS/IMU
  角）比较，且夹紧量把 IMU 角与编码器相对角混用，导致上位机可用行程被压到 7.4°。
  现已改为 **ENCODE 编码器相对角**语义，与 `0x0C` 回传的 `relative_angle` 同一坐标系，
  限位复用遥控器同一条 `gimbal_relative_angle_limit()`。
* **限位**：yaw 分支不夹紧（`rad_format` 回绕，可 360° 连续旋转）；pitch 夹紧到
  Flash 标定的 `[min_relative_angle, max_relative_angle]`（已扣除 `GIMBAL_CALI_REDUNDANT_ANGLE`）。
* **时间戳门控（易踩坑）**：`0x01` 的 `timestamp` 同时门控底盘与云台。只控云台时
  也必须让 `timestamp != 0`，否则整帧被固件当心跳丢弃，云台字段不生效。
  上位机驱动需按“底盘或云台任一路有效即填时间戳”实现。
* **刷新率**：云台指令需在 `gimbal_cmd_timeout_ms`（默认 300 ms）内持续刷新
  （建议 20 Hz），超时后驱动回填 NaN，固件释放云台交还遥控器。
* **单独控某个轴**：把另一个轴填成当前值即可（`gimbal_jog` 已实现）。
* **安全提醒**：若当前角度已在标定窗口之外，切到上位机控制的第一帧会把目标夹回
  窗口边界，云台会跳变。切控制前先把云台摆回窗口内，或先重新校准。
* 实测（改前，IMU 语义）：`delta=+0.15 rad (8.6°)`，IMU yaw `-1.3056 → -1.1663 → -1.2936`，
  跨度 7.98°；pitch 可用窗口仅 `0.347~0.477 rad`（7.4°），而遥控器可拉到 `-0.497 rad`，
  说明窗口来自标定数据而非机械限位。
