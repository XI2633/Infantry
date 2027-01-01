# Infantry 步兵机器人控制固件

STM32F407IGH6 + FreeRTOS 的 RoboMaster 步兵机器人底层控制固件，包含 IMU 姿态解算、CAN 云台/发射控制、DBUS 遥控解析和安全联锁。

## 硬件与外设

| 外设 | 用途 | 配置 |
|---|---|---|
| CAN1 | 拨弹盘、左右摩擦轮（M3508/C620） | 1 Mbps，反馈 0x201~0x203 |
| CAN2 | 云台 yaw / 上 pitch / 下 pitch（DM4310） | 1 Mbps，反馈 0x301~0x303，控制 0x3FE |
| USART3 | DBUS 遥控接收 | 100000，9 位，1 停止位，无校验，DMA1 Stream1 |
| USART1 | 上位机波形（vofa） | 115200 |
| SPI1 | BMI088 IMU | 主机，模式 3，5.25 MHz |
| TIM4/TIM10 | IMU 加热 PWM / 时基 | — |

系统时钟 168 MHz，APB1 42 MHz，APB2 84 MHz。

## 目录结构

```
Core/           CubeMX 生成代码 + main
Task_init/      任务创建、全局变量与通用函数、CAN 初始化、状态检测
IMU/            BMI088 驱动、VQF 姿态解算、静止校准、加热控制
remote/         DBUS 解析、遥控档位到模式的映射
gimbal/         云台控制与 CAN 收发
shoot/          发射机构控制与 CAN 收发
pid/            通用 PID 模块（含角度回绕、编码值回绕版本）
chassis/        底盘（当前为空）
```

## 编译

```bash
cmake --preset Debug
cmake --build --preset Debug
```

产物：`build/Debug/Infantry.elf / .bin / .hex`。

## 启动流程

```
main()
 ├─ HAL_Init / SystemClock_Config
 ├─ DWT_Init()                 // BMI088 微秒延时依赖 DWT
 ├─ 外设初始化（CAN/SPI/USART/TIM...）
 ├─ while (BMI088_init() != 0) {}   // 调度器启动前完成传感器初始化
 ├─ osKernelInitialize / MX_FREERTOS_Init
 └─ osKernelStart
```

> **当前状态：`All_Init()` 尚未被调用**，因此下面这些任务还没有被创建：
> `INS_Task`、`Gimbal_Task`、`Shoot_Task`、`Initialisation_Task`。
> 另外 `Start_Task` 只有声明没有定义，接上 `All_Init()` 之前需要补上。

### 任务

| 任务 | 周期 | 说明 |
|---|---|---|
| `INS_Task` | 1 ms | 读取 BMI088，VQF 解算，输出 `vqf_output`（deg / deg·s⁻¹） |
| `Gimbal_Task` | 2 ms | 模式分发 → 控制计算 → 0x3FE 一帧发送 |
| `Shoot_Task` | 2 ms | 模式分发 → 控制计算 → 0x200 一帧发送 |
| `Initialisation_Task` | 一次 | PID 初始化、状态清零、`Remote_Init()`，结束后 `vTaskDelete` |
| `Start_Task` | 计划 2 ms | 计划用于 `status_check()` / `remote_mode()` 等周期调度（待实现） |

所有任务栈 512 word（2 KiB），优先级 7；FreeRTOS 堆 32 KiB。

## 控制流程

### 遥控

DBUS 使用 IDLE + DMA 接收，长度 18 才解析，半帧自动丢弃并在下一帧重新对齐；接收错误（ORE/FE/NE）会自动重启。

`remote_mode()` 把左右拨杆的 9 种组合映射为 `Rc.gimbal_mode` / `Rc.shoot_mode`：

| 左拨 | 右拨 | 云台 | 发射 |
|---|---|---|---|
| 下 | 下 | stop | stop |
| 下 | 上 | common | feeding |
| 下 | 中 | common | onlyfriction |
| 上 | 上 | disable | disable |
| 上 | 中 | gyro | common |
| 上 | 下 | follow | common |
| 中 | 中 | aim | aim |
| 中 | 上 | lay | stop |
| 中 | 下 | lay | common |

### 云台（`gimbal/`）

- common / aim / gyro / follow：外环 IMU 角度（`PID_Angle_Control`）→ 内环 DM4310 速度（`PID_Control`），四个模式各用一组 PID 数组；
- lay / center：编码值外环（`PID_Encoder_Control`，周期 8192）→ 速度内环；
- 每周期把 yaw / 上 pitch / 下 pitch 三个输出写入 `Gimbal_data[3]`，由 `Gimbal_Send()` 打包成 0x3FE 一帧发送（4 × int16 小端）；
- stop 为主动刹车（目标速度 0），disable / 未知模式输出置 0。

### 发射（`shoot/`）

- 摩擦轮：左右各一个 PID，目标 ±7000 RPM；
- 拨弹：速度环目标 `v1`（计划约 2000 RPM），带堵转检测状态机（连续 50 次低速判堵转 → 反转 200 个周期 → 停 50 个周期 → 复位）；
- 每周期 `memset(shoot_data)` → 模式分发 → 各函数只写自己的输出 → `Shoot_Send()` 打包成 0x200 一帧发送；
- 停止/离线时 `shoot_data` 为 0，发出去就是 0 电流（stop 模式会写入刹车输出）。

### 安全联锁

- 6 路电机各有 `MotorCheck` 时间戳，CAN 接收中断里刷新；
- 超过 **20 ms** 没有反馈即判离线；
- `status_check()` 汇总 `gimbal_online` / `shoot_online` / `all_online`，并检测遥控 20 ms 超时（超时调用 `Remote_Clear()` 回中并置停止档）；
- 任意一路离线或遥控丢失，云台/发射任务进入停止分支，持续发送 0 电流。

## CAN 报文

| ID | 方向 | 内容 |
|---|---|---|
| 0x200 | 发送 | 槽 0：拨弹 0x201；槽 1：左摩擦 0x202；槽 2：右摩擦 0x203；槽 3：备用 |
| 0x201 / 0x202 / 0x203 | 接收 | M3508 反馈（角度 / RPM / 电流 / 温度） |
| 0x301 / 0x302 / 0x303 | 接收 | DM4310 反馈（yaw / 上 pitch / 下 pitch） |
| 0x3FE | 发送 | DM4310 控制：4 × int16 小端，依次为 yaw / 上 pitch / 下 pitch / 备用 |

CAN 已开启 `AutoBusOff`，bus-off 后总线恢复时硬件自动重新加入。

## 关键参数

| 宏 | 值 | 说明 |
|---|---|---|
| `MOTOR_TIMEOUT_MS` | 20 | 电机反馈超时 |
| `FRICTION_PID_LIMIT` | 5000 | 摩擦轮输出限幅 |
| `SHOOT_PID_LIMIT` | 8000 | 拨弹输出限幅 |
| `SingleShot` | 19456 | 单发编码值（8192 × 19 / 8） |
| `DM4310_encoder` | 0（待定） | 目前云台代码直接使用 8192.0f |
| `CAL_ON_STARTUP` | 0 | 关闭启动静止校准，使用 `bias_config.h` 中的固定零偏 |

IMU：VQF 陀螺周期 1 ms，加速度周期 2.5 ms；加热目标 36 °C。

## 当前未完成项与接入位置

下表列出所有已定义但未调用、已声明但未定义、以及参数未填的内容，方便直接定位。

| 符号 / 参数 | 当前状态 | 定义位置 | 需要接入或补充的位置 |
|---|---|---|---|
| `Start_Task` | **已声明，未定义** | 声明在 `Task_init/Task_Init.h` | 需在 `Task_init/Task_Init.c` 或 `task_start.c` 中实现；建议作为 2 ms 周期任务，调用 `status_check()`、`remote_mode()` |
| `All_Init()` | 已定义，**未被调用** | `Task_init/Task_Init.c` | 在 `Core/Src/freertos.c` 的 `StartDefaultTask` 中调用（或在 `main` 的 `osKernelStart` 之前） |
| `CAN_INIT()` | 已定义，**未被调用** | `Task_init/can_init.c` | 在 `Initialisation_Task` 中调用 `CAN_INIT(&hcan1); CAN_INIT(&hcan2);` |
| `status_check()` | 已定义，**未被调用** | `Task_init/task_start.c` | 由 `Start_Task` 每 2 ms 调用一次 |
| `remote_mode()` | 已定义，**未被调用** | `Task_init/user_init.c` | 由 `Start_Task` 每 2 ms 调用一次 |
| `Remote_Clear()` | 已接入 | `remote/remote.c` | 已在 `status_check()` 的遥控超时分支中调用 |
| `Remote_check()` | 已定义，未使用；依赖的 `Time_out.can_time` 从未赋值 | `remote/remote.c` | 若启用，需在 CAN 分发回调中补 `Time_out.can_time`；当前遥控超时在 `status_check()` 里独立计算 |
| `Gimbal_Center()` | 已实现，**未被调用** | `gimbal/gimbal.c` | 在启动归中阶段调用（`Initialisation_Task` 或模式调度中） |
| `single_shoot()` | 已实现，**未被调用** | `shoot/shoot.c` | 需要触发来源，并补 `Flag.singleshoot` 复位、到位/超时、反馈有效性检查 |
| `Flag.lay` | 只被清 0，**没有置 1 来源** | `user_init.h` 的 `efalg` | 由遥控按键或上层模式置位 |
| `lay_control` 的输出 | `Gimbal_data[0]/[1]` 未赋值 | `gimbal/gimbal.c` | 在函数内补齐，或由任务循环每周期清零 `Gimbal_data` |
| `pitch_max` / `pitch_min` | 均为 `0.0f`，导致俯仰目标恒为 0° | `Task_init/user_init.h` | 填入实际机械上下限（注意 IMU 角度符号） |
| `yaw_center` / `pitch_up_center` / `pitch_down_center` / `pitch_under_center` | 均为 `0.0f` | `Task_init/user_init.h` | 实测机械中心对应的编码值 |
| PID 增益 | `Pid_Init(..., 0, 0, 0, 0)` | `Task_init/user_init.c` | 在 `PID_shoot_init()` / `PID_gimbal_init()` 中整定 |
| `v1` | `0.0f`，从未赋值 | `shoot/shoot.c` | 上层按扳机或固定值写入（计划约 2000 RPM） |
| `DM4310_encoder` | `0.0f`，未被使用 | `Task_init/user_init.h` | 云台代码目前直接写 `8192.0f`；协议确认后统一 |

> 表中的行号会随代码变化，请以符号名搜索为准。

### 只能上台确认的项

- 摩擦轮左右对应与旋转方向（`shoot_data[1]` / `[2]`）；
- 拨弹盘正方向；
- DM4310 0x3FE 四个槽位顺序、控制值量纲、编码器一圈计数；
- 下 pitch 在 common/aim/gyro/follow 模式下输出 0 电流，双 pitch 结构是否会掉；
- `angle_cal_pitch` 的目标范围与 IMU 水平读数是否匹配。

## 注意事项

- 所有中断优先级均为 5，等于 `configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY`，可在 ISR 中调用 `FromISR` API；不要调高到 4 以上。
- 控制周期固定 2 ms，PID 没有显式 dt，修改周期后需要重新整定。
- 电机在线检测使用 `HAL_GetTick()`；遥控超时使用 `xTaskGetTickCount()`，两者不要混用。
- `vofa_send()` 是阻塞式 `HAL_UART_Transmit`（`HAL_MAX_DELAY`），不要放进 2 ms 控制循环。
- 遥控发射端关闭但接收机仍供电时，DBUS 会继续发送失控保护帧，MCU 无法区分，只会使用接收机给出的保护值。