# 上下位机 USB 标准二进制协议

当前固件通过 USB CDC 与上位机通信，应用层不再启用 ASCII 云台命令、
`G/S` 调试命令、43 字节 `SP` 状态帧或自定义 `0x21` 云台命令包。

## 帧结构

所有数据包均为小端二进制帧：

```text
0x5A | len | id | CRC8 | timestamp | data | CRC16
```

| 字段 | 长度 | 说明 |
|---|---:|---|
| `sof` | 1 | 固定为 `0x5A` |
| `len` | 1 | `timestamp + data` 的总长度，不包含帧头和 CRC16 |
| `id` | 1 | 数据包类型 |
| `CRC8` | 1 | 覆盖 `sof/len/id` |
| `timestamp` | 4 | 下位机毫秒时间或上位机命令有效标志 |
| `data` | n | 包类型对应的有效数据 |
| `CRC16` | 2 | 覆盖帧头到 `data` 结尾 |

CRC8 初始值为 `0xFF`，CRC16 初始值为 `0xFFFF`，算法与
`standard_robot_pp_ros2` 一致。

## 上位机发送

### `0x01` 机器人控制包

总长 49 字节，`len = 43`：

| 偏移 | 字段 | 类型 |
|---:|---|---|
| 0-1 | `0x5A`、`len` | `uint8[2]` |
| 2 | `id = 0x01` | `uint8` |
| 3 | CRC8 | `uint8` |
| 4-7 | `timestamp` | `uint32` |
| 8-19 | `vx/vy/wz` | 3 个 `float32` |
| 20-35 | `chassis.roll/pitch/yaw/leg_lenth` | 4 个 `float32` |
| 36-43 | `gimbal.pitch/yaw` | 2 个 `float32` |
| 44 | `shoot.fire` | `uint8` |
| 45 | `shoot.fric_on` | `uint8` |
| 46 | `tracking` | `uint8`，0 = 无请求，2 = 小陀螺自转并锁存云台当前世界角 |
| 47-48 | CRC16 | `uint16` |

当前下位机处理规则：

- `timestamp = 0` 视为无控制，不刷新底盘或云台目标。
- `vx/vy` 必须在 `[-5, 5] m/s` 内，`wz` 必须在 `[-20, 20] rad/s` 内。
- 云台角度合法时，标准包中的 `pitch/yaw` 作为上位机云台目标。
- 遥控器 Yaw/Pitch 摇杆、鼠标 Yaw/Pitch 或对应云台按键有输入时，
  遥控器立即接管云台。
- 遥控器最后一次云台输入后继续保持 300 ms 优先权，然后交还持续刷新的
  上位机目标，避免输入死区附近反复切换。
- 云台模式拨杆下拨、进入云台校准或进入无力状态时，遥控器/安全状态始终优先。
- `tracking` 字段保留为标准协议字段，可用于视觉跟踪状态，但不再作为云台
  目标是否有效的唯一开关。
- `tracking == 2` 且处于 JETSON 接管条件（DBUS 丢失、控制指令新鲜）时，底盘进入
  小陀螺自转（目标 3 rad/s）；云台锁存进入时刻的当前 IMU 世界绝对角并保持，忽略
  `0x01` 中的 `gimbal.pitch/yaw` 目标（0 值也是有效目标，不能把云台复位到世界 0°）。
  `tracking != 2`、指令超时或进入校准/遥控优先后释放，恢复原 USB/遥控云台逻辑。
  RC 在线时 `tracking == 2` 不接管底盘自转参数，仍按遥控器小陀螺逻辑运行。
- 发射和摩擦轮字段已按协议保留位置，但通信层暂未把它们接入发射控制。

## 下位机回传

| ID | 包内容 | 总长度 | 发送周期 |
|---|---|---:|---:|
| `0x02` | IMU 欧拉角、三轴角速度 | 34 | 20 ms |
| `0x03` | 机器人机构类型与在线状态 | 13 | 20 ms |
| `0x08` | 底盘实测 `vx/vy/wz` | 22 | 20 ms |
| `0x0C` | 云台 `pitch/yaw` 关节角 | 18 | 20 ms |

四类包按 `0x02 -> 0x03 -> 0x08 -> 0x0C` 循环，每 5 ms 发送一个，
因此每类包的周期为 20 ms。对应 ROS 话题为：

```text
/serial/imu
/serial/robot_state_info
/serial/robot_motion
/serial/gimbal_joint_state
```

## 上位机同步修改点

当前上位机工作空间仍使用自定义 `0x21` 云台包。为保证完整云台控制，
算法组需要：

1. 不再构造和发送 `SendGimbalCmdData`（ID `0x21`）。
2. 在 `cmdGimbalJointCallback()` 中把云台角度写入
   `send_robot_cmd_data_.data.gimbal.pitch/yaw`。
3. 收到云台命令时保证 `0x01` 包的 `timestamp` 非零。
4. 视觉跟踪有效时可以继续填写
   `send_robot_cmd_data_.data.tracking.tracking`，用于传递跟踪状态。

上位机现有 `0x5A` 收包器和上述四类遥测包的解析器可以保持不动。
