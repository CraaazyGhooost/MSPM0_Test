# MSPM0 智能循迹小车

基于 TI MSPM0G3507 微控制器的智能循迹小车控制固件，具备双电机 FOC 速度闭环、8路灰度传感器黑线检测、串级 PID 循迹控制，以及调试串口在线调参等能力。

## 硬件平台

| 项目 | 说明 |
|------|------|
| MCU | MSPM0G3507 (Cortex-M0+, 80MHz) |
| 封装 | LQFP-64 (PM) |
| SDK | MSPM0 SDK v2.10.00.04 |
| IDE | Code Composer Studio Theia |

## 工程结构

```
├── MSPM0_Test.c        # 主程序入口，系统初始化和主循环
├── MSPM0_Test.syscfg   # SysConfig 外设/引脚配置文件
├── pid.c / pid.h       # 通用位置式 PID 控制器
├── motor.c / motor.h   # 双路电机：编码器测速 + 速度环 PID + H 桥 PWM 输出
├── gray_sensor.c / .h  # 8 路灰度传感器：模拟选路 ADC 采样 + 黑线偏移计算
├── trace_control.c / .h # 寻迹位置环：根据黑线偏移做差速转向控制
├── imu_control.c / .h # IMU 姿态环：根据 JY901 yaw 做原地转弯和直线保持
├── adc_trace.c / .h    # 单通道 ADC 循迹采样（预留）
├── debug_uart.c / .h   # 调试串口：周期数据上报 + 文本命令在线调参
├── jy901.c / .h        # JY901 陀螺仪：UART 接收解析姿态角
├── step_motor.c / .h   # 双路步进电机：PWM STEP 脉冲 + DIR 方向控制
├── zdt_stepper_uart.c / .h # ZDT 步进驱动器：TTL 串口命令发送
├── rpi_uart.c / .h     # 树莓派串口通信：固定帧二进制协议（备用）
├── led_blink.c / .h    # 指示灯：12 种预设闪烁模式
├── time_slice.c / .h   # 软件时间片调度（基于 1ms 定时中断）
```

## 控制架构

```
灰度传感器 → 黑线偏移计算 → 位置环 PID (trace_control) → 左/右目标速度
                                                              ↓
编码器 A/B → 位置累加 → 速度计算 → 速度环 PID ×2 (motor) → H 桥 PWM ×4
```

- **位置环**：以黑线偏移量（单位：0.001 倍探头间距）为反馈，输出左右电机差速值
- **速度环**：以编码器脉冲/秒为反馈，PID 输出 PWM 占空比控制电机转速
- **串级结构**：位置环为外环，速度环为内环；位置环输出叠加到基础速度后写入速度环目标

## 重要接口

### PID 控制器 (`pid.h`)

```c
typedef struct {
    float actual, target;
    float err, err_last, err_diff, err_inti;
    float kp, ki, kd;
    float max_inti, max_control;
    float control;
} PID;

void PIDInit(volatile PID* pid, float kp, float ki, float kd,
             float max_inti, float max_control);
void PIDReset(volatile PID* pid);
void PIDSetTarget(volatile PID* pid, float target);
void PIDSetActual(volatile PID* pid, float actual);
float PIDCalculate(volatile PID* pid);
```

标准位置式 PID，含积分限幅 (`max_inti`) 和输出限幅 (`max_control`)。每轮控制前调用 `PIDSetTarget()` / `PIDSetActual()`，然后调用 `PIDCalculate()` 获取控制量。

### 电机控制 (`motor.h`)

```c
extern volatile int32_t motor_position_count[2];      // 编码器位置计数
extern volatile int32_t motor_speed_counts_per_s[2];  // 当前速度 (counts/s)
extern volatile int32_t motor_target_speed_counts_per_s[2]; // 目标速度
extern volatile int32_t motor_pwm_output[2];          // 当前 PWM 输出
extern volatile bool motor_closed_loop_enabled[2];     // 速度环使能
extern volatile PID motor_speed_pid[2];               // 速度环 PID 参数

void MotorInit(void);       // 初始化编码器和 PWM
void MotorTick1ms(void);    // 每 1ms 调用，测速周期 50ms
void MotorStopAll(void);    // 停止全部电机
```

**使用方法**：设置 `motor_closed_loop_enabled[i] = true` 并写入 `motor_target_speed_counts_per_s[i]` 即可启动速度闭环。在线调参直接修改 `motor_speed_pid[i].kp/ki/kd`。`MotorTick1ms()` 由时间片调度器每 1ms 调用，内部每 50ms 执行一次速度计算和 PID 更新。

### 灰度传感器 (`gray_sensor.h`)

```c
extern volatile bool gray_sensor_sample_pending;  // 采样标志（时间片置位）

void GraySensorInit(void);           // 初始化 ADC 和状态
void GraySensorSampleTask(void);     // 采集全部 8 路传感器
int32_t GraySensorGetLineOffset(void);    // 黑线偏移 (-3500 ~ 3500)
bool GraySensorLineDetected(void);        // 是否检测到有效黑线
uint16_t GraySensorGetLineContrast(void); // 黑白对比度 (max-min)
uint16_t GraySensorGetRawValue(uint32_t channel); // 单路原始 ADC 值
void GraySensorGetRawValues(uint16_t* result);    // 全部 8 路原始值
```

黑线偏移算法基于加权质心法：对 8 路 ADC 值做最大最小值差分，扣除噪声门限后加幂平均，得到 ±3500 范围的偏移量。单位为 0.001 倍相邻探头间距（如 1000 ≈ 偏右 1 个探头间距）。

### 寻迹位置环 (`trace_control.h`)

```c
extern volatile PID trace_position_pid;             // 位置环 PID 参数
extern volatile bool trace_control_enabled;         // 位置环使能标志

void TraceControlInit(void);        // 初始化位置环
void TraceControlUpdate(void);      // 根据灰度偏移更新左右电机速度
void TraceControlSetBaseSpeed(int32_t speed_counts_per_s); // 设置基础速度
void TraceControlSetEnabled(bool enabled);          // 使能/关闭寻迹
```

每轮灰度采样后调用 `TraceControlUpdate()`，内部读取黑线偏移运行位置环 PID，以差速形式调节左右电机。黑线丢失时自动复位并停车。

### IMU 姿态环 (`imu_control.h`)

```c
extern volatile PID imu_turn_angle_pid;       // 原地转弯角度环 PID 参数
extern volatile PID imu_straight_yaw_pid;     // 直线 yaw 保持 PID 参数
extern volatile ImuControlMode imu_control_mode;
extern volatile float imu_turn_error_deg;     // 原地转弯角度误差
extern volatile float imu_straight_error_deg; // 直线 yaw 误差

void ImuControlInit(void);
bool ImuControlStartTurn(float angle_deg);
bool ImuControlStartStraight(int32_t base_speed_counts_per_s);
bool ImuControlStartStraightWithYaw(float target_yaw_deg, int32_t base_speed_counts_per_s);
void ImuControlUpdate(void);
void ImuControlStop(void);
```

原地转弯模式启动时记录 JY901 当前 yaw，后续用 yaw 增量累计相对转角，PID 输出写入两路电机速度环目标：左轮为 `+speed`，右轮为 `-speed`。直线模式以当前 yaw 或指定 yaw 为目标，yaw PID 输出左右轮差速，叠加到基础前进速度上。若实车修正方向相反，可在 `imu_control.c` 中调整左右轮符号宏。

### 步进电机 (`step_motor.h`)

```c
extern volatile int32_t step_motor_target_speed_pps[2]; // 目标速度，单位 pps
extern volatile int32_t step_motor_actual_speed_pps[2]; // 当前实际输出速度
extern volatile bool step_motor_enabled[2];             // STEP 输出使能状态

void StepMotorInit(void);
bool StepMotorSetSpeed(uint32_t motor_index, int32_t speed_pps);
bool StepMotorSetSpeeds(int32_t motor0_speed_pps, int32_t motor1_speed_pps);
void StepMotorStop(uint32_t motor_index);
void StepMotorStopAll(void);
uint32_t StepMotorGetMaxSpeedPps(void);
uint32_t StepMotorGetMaxSpeedPpsForMotor(uint32_t motor_index);
uint32_t StepMotorGetSharedSpeedPps(void);
```

速度单位为 `pps`（STEP 脉冲/秒），正负号表示方向，0 表示停止。当前 SysConfig 把两路 STEP 分别放在 `Step1/TIMG8` 和 `Step2/TIMG0`，两路可同时输出不同绝对值的脉冲频率。超出对应定时器上限的速度会被限幅到该路最大可输出频率。

### ZDT TTL 步进驱动器 (`zdt_stepper_uart.h`)

```c
void ZdtStepperUartInit(void);
bool ZdtStepperEnable(uint8_t motor_addr, bool enable, bool sync);
bool ZdtStepperSetSpeed(uint8_t motor_addr, int16_t speed_rpm);
bool ZdtStepperSetSpeedEx(uint8_t motor_addr, int16_t speed_rpm,
    uint8_t acceleration, bool sync);
bool ZdtStepperSetTargetPosition(uint8_t motor_addr,
    int32_t target_pulses, uint16_t speed_rpm);
bool ZdtStepperMoveAbsolute(uint8_t motor_addr, int32_t target_pulses,
    uint16_t speed_rpm, uint8_t acceleration, bool sync);
bool ZdtStepperMoveRelative(uint8_t motor_addr, int32_t pulses,
    uint16_t speed_rpm, uint8_t acceleration, bool sync);
bool ZdtStepperStop(uint8_t motor_addr, bool sync);
bool ZdtStepperSyncMove(uint8_t motor_addr);
```

`motor_addr` 为驱动器地址，`1` 表示第 1 个电机，`2` 表示第 2 个电机，`0` 为广播地址。正速度或正位置按协议方向 `CW` 发送，负值按 `CCW` 发送；如需明确指定方向，可调用 `ZdtStepperSetSpeedRaw()` 或 `ZdtStepperSetPositionRaw()`。底层使用 `UART_GYRO_INST` 发送 TTL 串口帧，JY901 仍负责该串口的 RX 中断解析。

### 调试串口 (`debug_uart.h`)

```c
void DebugUartInit(void);
void DebugUartSetChannel(uint32_t channel, const volatile float* value);
void DebugUartSetChannelCount(uint32_t count);
void DebugUartSend(void);            // 发送所有绑定通道的值
void DebugUartProcessCommands(void); // 处理接收命令（主循环中持续调用）
```

**绑定调试变量示例**（主文件中）：
```c
DebugUartSetChannel(0, &debug_ch1);  // ch1 = 黑线偏移
DebugUartSetChannel(1, &debug_ch2);  // ch2 = 黑线检测标志
DebugUartSetChannelCount(2);
```

**串口命令一览**（115200 baud，文本格式，换行结束）：

| 命令 | 说明 |
|------|------|
| `speed1=500` | 设置电机 1 目标速度 |
| `speed2=-300` | 设置电机 2 目标速度 |
| `kp1=0.25` / `ki2=0.1` | 设置电机 1/2 速度环 PID 参数 |
| `tkp=0.4` / `tki=0.01` | 设置寻迹位置环 PID 参数 |
| `base=2000` | 设置寻迹基础前进速度 |
| `trace=0` / `trace=1` | 关闭/开启寻迹位置环 |
| `turn=90` | 关闭寻迹并启动原地相对转弯 90° |
| `akp=35` / `aki=0` / `akd=0` | 设置原地转弯角度环 PID 参数 |
| `turnmax=1600` / `turntol=2` | 设置转弯速度限幅和到达角度阈值 |
| `straight=2000` / `yawline=2000` | 关闭寻迹，以当前 yaw 为目标直线行驶 |
| `yawtarget=30` | 以指定 yaw 角作为目标方向直线行驶 |
| `ykp=30` / `yki=0` / `ykd=0` | 设置直线 yaw 保持 PID 参数 |
| `yawbase=2000` / `yawmax=1200` | 设置直线基础速度和 yaw 差速限幅 |
| `zspeed1=120` / `zsp2=-80` | 设置 ZDT 地址 1/2 的速度，单位 rpm，正负号表示方向 |
| `zpos1=6400` / `zabs2=-3200` | 设置 ZDT 地址 1/2 的绝对目标位置，单位脉冲 |
| `zrel1=1600` | 设置 ZDT 地址 1 相对运动距离，单位脉冲 |
| `zen1=1` / `zen1=0` | 使能/失能 ZDT 地址 1 |
| `zpspeed=1000` | 设置 `zposN`/`zrelN` 使用的位置模式速度，单位 rpm |
| `zacc=10` | 设置后续 ZDT 命令使用的加速度参数 |
| `zsync=1` / `zsync=0` | 设置后续 ZDT 命令是否使用同步标志 |
| `zgo` / `zgo1` | 广播或指定地址执行同步运动 |
| `zstop` / `zstop1` | 广播或指定地址停止 ZDT 步进电机 |
| `zclrpos1` | 清零 ZDT 地址 1 的当前位置 |
| `stop` | 停车、停止 ZDT 广播运动并关闭寻迹 |

### JY901 陀螺仪 (`jy901.h`)

```c
typedef struct {
    float acc_x_g, acc_y_g, acc_z_g;
    float gyro_x_dps, gyro_y_dps, gyro_z_dps;
    float roll_deg, pitch_deg, yaw_deg;
    float temperature_c;
} Jy901Data;

extern volatile bool jy901_sample_pending;

void Jy901Init(void);
bool Jy901ReadData(Jy901Data* data);
bool Jy901DataReady(void);
```

JY901 通过 `UART_GYRO` 接入，默认按模块周期上报数据解析。协议帧长 11 字节，帧头 `0x55`，类型 `0x51/0x52/0x53` 分别对应加速度、角速度、姿态角，最后 1 字节为前 10 字节累加和。当前主程序每 50ms 读取一次缓存姿态角，并通过调试串口输出：

- `ch1`：roll，单位 deg
- `ch2`：pitch，单位 deg
- `ch3`：yaw，单位 deg

### 时间片调度 (`time_slice.h`)

```c
typedef struct {
    uint32_t cnt_10ms, cnt_50ms, cnt_100ms, cnt_200ms;
} TimeSlice;

void TimeSliceCheck(TimeSlice* time_slice);
```

由 1ms 定时器中断驱动。当前任务分配：
- **1ms**：电机测速和速度环更新
- **10ms**：触发灰度传感器采样标志
- **50ms**：触发 JY901 姿态数据读取标志
- **100ms**：发送调试串口数据 + 翻转测试 LED
- **200ms**：刷新 LED 闪烁序列

### LED 闪烁 (`led_blink.h`)

```c
typedef enum {
    LED_BLINK_ALTERNATE, LED_BLINK_ALL_FLASH, LED_BLINK_LEFT_RIGHT,
    LED_BLINK_ALL_ON, LED_BLINK_ALL_OFF,
    LED_BLINK_LED1_FLASH, LED_BLINK_LED2_FLASH, LED_BLINK_LED3_FLASH,
    LED_BLINK_PAIR_ALTERNATE, LED_BLINK_FILL_UP, LED_BLINK_DRAIN_DOWN,
    LED_BLINK_HEARTBEAT, LED_BLINK_MODE_COUNT
} LedBlinkMode;

void LedBlinkSetMode(LedBlinkMode mode);
void LedBlinkTask(void);  // 每 200ms 调用一次，刷新一步
```

## SysConfig 外设总览

| 外设实例 | 引脚 | 用途 |
|----------|------|------|
| ADC0 / Trace | PA27 | 灰度传感器 ADC 输入 |
| TIMA0 / Motor | PA8, PA9, PA15, PA12 | 双路 H 桥 PWM（4通道） |
| TIMG8 / Step1 | PB10 | 0 号步进电机 STEP PWM |
| TIMG0 / Step2 | PA24 | 1 号步进电机 STEP PWM |
| TIMG6 / Servo | PA29, PA30 | 舵机 PWM |
| TIMA1 / TIM_Slice | — | 1ms 定时器 |
| UART0 / UART_Debug | PA28 (TX), PA31 (RX) | 调试串口 115200 |
| UART1 / UART_RPi | PA17 (TX), PA18 (RX) | 树莓派串口 115200（备用） |
| UART2 / UART_HMI | PA21 (TX), PA22 (RX) | HMI 串口 115200 |
| UART3 / UART_GYRO | PA14 (TX), PA25 (RX) | 陀螺仪 / ZDT TTL 步进驱动器串口 115200 |
| CANFD0 / MCAN0 | PA26 (TX), PA13 (RX) | ZDT 步进驱动器 CAN 通信 |
| GPIOB / Encoder | PB2, PB3, PB15, PB16 | 双路编码器 A/B 相 |
| GPIOB / LEDs | PB23, PB24, PB25 | 三色状态 LED |
| GPIOB / ADC_Choose | PB14, PB20, PB21 | 灰度传感器选路地址 |
| GPIOB / KEY | PB17, PB18 | 按键输入 |
| GPIOB / Test | PB22 | 测试 LED |
| GPIOB / Beep | PB26 | 蜂鸣器 |
| GPIOB / Laser | PB13 | 激光 |
| GPIOA / Step_Dir | PA16, PA23 | 步进电机方向控制 |

## 构建与烧录

1. 使用 Code Composer Studio Theia 打开工程目录
2. SysConfig 会自动生成 `ti_msp_dl_config.h/c`（外设初始化代码）
3. 编译：`Project → Build Project`
4. 烧录/调试：`Run → Debug`，使用 XDS110 或板载调试器

## 主循环流程

```
syscfg_init → 各模块初始化 → 绑定调试通道 → 使能定时中断
                                ↓
                    主循环: WFI 等待中断唤醒
                                ↓
                    处理调试串口命令 (非中断上下文)
                                ↓
                    判断灰度采样标志 → 执行采样任务
                                ↓
                    更新寻迹位置环 → 切换 LED 闪烁模式
                                ↓
                    写入 debug 变量用于串口周期上报
```
