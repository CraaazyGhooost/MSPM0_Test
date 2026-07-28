/*
 * 模块名称：调试串口实现
 * 功能说明：
 * - 实现调试串口的数据发送和文本命令接收。
 * - 负责按行缓存命令，并将解析结果转发给电机控制模块。
 *
 * 对外接口：
 * - DebugUartInit()：初始化调试串口模块。
 * - DebugUartSetChannel() / DebugUartSetChannelCount()：配置调试发送通道。
 * - DebugUartSend()：发送当前调试变量值。
 * - DebugUartProcessCommands()：解析并执行文本命令。
 * - DebugUartCommandPending()：判断是否有待处理命令。
 *
 * 已支持命令示例：
 * - speed1=500
 * - speed2=-300
 * - kp1=0.56
 * - ki2=0.0006
 * - tkp=0.4
 * - akp=35.0
 * - ykp=30.0
 * - base=2000
 * - trace=0
 * - turn=90
 * - straight=2000
 * - stop
 * - zspeed1=120
 * - zpos2=6400
 * - zrel3=-1600
 * - zpspeed=800
 * - zacc=10
 * - zsync=1
 * - zgo
 * - zstop1
 *
 * 调用流程：
 * 1. 初始化时调用 DebugUartInit()。
 * 2. 主循环中反复调用 DebugUartProcessCommands()。
 * 3. 周期任务中调用 DebugUartSend() 输出调试信息。
 *
 * 注意事项：
 * - 串口中断只负责收字节和组一行命令，真正执行放在主循环。
 * - 本模块依赖 motor、trace_control 和 imu_control 模块提供的控制接口。
 */
#include "debug_uart.h"

#include <ctype.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "motor.h"
#include "ti_msp_dl_config.h"
#include "trace_control.h"
#include "imu_control.h"
#include "zdt_stepper_uart.h"

#define DEBUG_UART_RX_BUF_LEN  64U
#define DEBUG_UART_ARRAY_SIZE(array) \
    (sizeof(array) / sizeof((array)[0]))
#define DEBUG_UART_ZDT_DEFAULT_POS_SPEED_RPM    (1000U)

typedef bool (*DebugUartValueHandler)(float value);

typedef struct {
    char prefix;
    volatile PID* pid;
} DebugUartPidGroup;

typedef struct {
    const char* key;
    DebugUartValueHandler handler;
} DebugUartValueCommand;

static const volatile float* debug_vars[DEBUG_UART_CH_MAX];
static uint32_t debug_var_count;
static char debug_uart_buf[128];
static volatile char debug_rx_buf[DEBUG_UART_RX_BUF_LEN];
static char debug_cmd_buf[DEBUG_UART_RX_BUF_LEN];
static volatile uint32_t debug_rx_index;
static volatile bool debug_cmd_ready;
static volatile bool debug_rx_overflow;
static uint16_t debug_zdt_position_speed_rpm;
static uint8_t debug_zdt_acceleration;
static bool debug_zdt_sync;

// 按文本内容执行一条调试串口命令。
static void DebugUartProcessLine(const char* line);
// 把 kp/ki/kd 指令直接写入指定电机的速度环 PID 参数。
static bool DebugUartApplyMotorGainCommand(const char* key,
    uint32_t motor_index, float value);
// 把带前缀的 PID 调参命令写入对应控制环。
static bool DebugUartApplyPrefixedPidGainCommand(const char* key, float value);
// 处理只需要写入一个数值的命令。
static bool DebugUartApplyValueCommand(const char* key, float value);
// 拆分形如 prefix123 的带编号命令。
static bool DebugUartSplitNumberedKey(const char* key, char* prefix_buf,
    uint32_t prefix_buf_len, uint32_t* number);
// 处理 ZDT 步进驱动器带编号赋值命令。
static bool DebugUartHandleZdtNumberedCommand(const char* key,
    uint32_t motor_addr, float value, const char* line);
// 处理 ZDT 步进驱动器无参数文本命令。
static bool DebugUartHandleZdtTextCommand(const char* line);
// 解析形如 key=value 的文本命令。
static bool DebugUartParseAssign(const char* line, char* key_buf, uint32_t key_buf_len, float* value);

// 发送一个字符到调试串口。
static void DebugUartSendChar(char ch)
{
    // 阻塞发送一个字符。
    DL_UART_Main_transmitDataBlocking(UART_Debug_INST, (uint8_t) ch);
}

// 发送一整串字符串到调试串口。
static void DebugUartSendString(const char* str)
{
    // 逐字符发送一个以空字符结尾的字符串。
    while (*str != '\0') {
        DebugUartSendChar(*str++);
    }
}

// 发送一条带前缀的调试提示信息。
static void DebugUartSendStatus(const char* prefix, const char* detail)
{
    // 组装并发送一行状态文本。
    int len;

    len = snprintf(debug_uart_buf, sizeof(debug_uart_buf), "%s%s\r\n", prefix, detail);
    if ((len <= 0) || ((uint32_t) len >= sizeof(debug_uart_buf))) {
        return;
    }

    DebugUartSendString(debug_uart_buf);
}

static void DebugUartSendOk(const char* detail)
{
    DebugUartSendStatus("ok:", detail);
}

static void DebugUartSendError(const char* detail)
{
    DebugUartSendStatus("err:", detail);
}

// 去掉字符串前后的空白字符。
static void DebugUartTrim(char* str)
{
    // 去掉字符串首尾空白并压紧内容。
    uint32_t start;
    uint32_t end;
    uint32_t len;

    len = (uint32_t) strlen(str);
    start = 0U;
    while ((start < len) && isspace((unsigned char) str[start])) {
        start++;
    }

    end = len;
    while ((end > start) && isspace((unsigned char) str[end - 1U])) {
        end--;
    }

    if (start > 0U) {
        memmove(str, &str[start], end - start);
    }
    str[end - start] = '\0';
}

// 解析形如 key=value 的文本命令。
static bool DebugUartParseAssign(const char* line, char* key_buf, uint32_t key_buf_len, float* value)
{
    // 从文本中拆出键名和值。
    const char* equal;
    char* end_ptr;
    uint32_t key_len;

    equal = strchr(line, '=');
    if ((equal == NULL) || (value == NULL) || (key_buf == NULL) || (key_buf_len < 2U)) {
        return false;
    }

    key_len = (uint32_t) (equal - line);
    if ((key_len == 0U) || (key_len >= key_buf_len)) {
        return false;
    }

    memcpy(key_buf, line, key_len);
    key_buf[key_len] = '\0';
    DebugUartTrim(key_buf);
    *value = strtof(equal + 1, &end_ptr);
    if (end_ptr == (equal + 1)) {
        return false;
    }

    while (*end_ptr != '\0') {
        if (!isspace((unsigned char) *end_ptr)) {
            return false;
        }
        end_ptr++;
    }

    return true;
}

// 拆分形如 prefix123 的带编号命令。
static bool DebugUartSplitNumberedKey(const char* key, char* prefix_buf,
    uint32_t prefix_buf_len, uint32_t* number)
{
    uint32_t len;
    uint32_t digit_start;
    uint32_t i;
    uint32_t value;
    uint32_t digit;

    if ((key == NULL) || (prefix_buf == NULL) ||
        (number == NULL) || (prefix_buf_len < 2U)) {
        return false;
    }

    len = (uint32_t) strlen(key);
    if (len < 2U) {
        return false;
    }

    digit_start = len;
    while ((digit_start > 0U) &&
        isdigit((unsigned char) key[digit_start - 1U])) {
        digit_start--;
    }

    if ((digit_start == 0U) || (digit_start == len) ||
        (digit_start >= prefix_buf_len)) {
        return false;
    }

    value = 0U;
    for (i = digit_start; i < len; i++) {
        digit = (uint32_t) (key[i] - '0');
        if (value > ((UINT32_MAX - digit) / 10U)) {
            return false;
        }
        value = (value * 10U) + digit;
    }

    memcpy(prefix_buf, key, digit_start);
    prefix_buf[digit_start] = '\0';
    *number = value;

    return true;
}

static bool DebugUartFloatToInt16(float value, int16_t* output)
{
    if ((output == NULL) ||
        (value < (float) INT16_MIN) || (value > (float) INT16_MAX)) {
        return false;
    }

    *output = (int16_t) value;

    return true;
}

static bool DebugUartFloatToInt32(float value, int32_t* output)
{
    if ((output == NULL) ||
        (value < (float) INT32_MIN) || (value > (float) INT32_MAX)) {
        return false;
    }

    *output = (int32_t) value;

    return true;
}

static bool DebugUartFloatToUint16(float value, uint16_t* output)
{
    if ((output == NULL) ||
        (value < 0.0f) || (value > (float) UINT16_MAX)) {
        return false;
    }

    *output = (uint16_t) value;

    return true;
}

static bool DebugUartFloatToUint8(float value, uint8_t* output)
{
    if ((output == NULL) ||
        (value < 0.0f) || (value > (float) UINT8_MAX)) {
        return false;
    }

    *output = (uint8_t) value;

    return true;
}

static bool DebugUartApplyPidGainCommand(volatile PID* pid,
    const char* key, float value)
{
    if ((pid == NULL) || (key == NULL)) {
        return false;
    }

    if (strcmp(key, "kp") == 0) {
        pid->kp = value;
    } else if (strcmp(key, "ki") == 0) {
        pid->ki = value;
    } else if (strcmp(key, "kd") == 0) {
        pid->kd = value;
    } else {
        return false;
    }

    return true;
}

// 把 kp/ki/kd 指令直接写入指定电机的速度环 PID 参数。
static bool DebugUartApplyMotorGainCommand(const char* key,
    uint32_t motor_index, float value)
{
    // 根据键名更新指定电机的 PID 参数。
    if (motor_index >= 2U) {
        return false;
    }

    return DebugUartApplyPidGainCommand(&motor_speed_pid[motor_index],
        key, value);
}

// 把带前缀的 PID 调参命令写入对应控制环。
static bool DebugUartApplyPrefixedPidGainCommand(const char* key, float value)
{
    static const DebugUartPidGroup pid_groups[] = {
        {'t', &trace_position_pid},
        {'a', &imu_turn_angle_pid},
        {'y', &imu_straight_yaw_pid}
    };
    uint32_t i;

    if ((key == NULL) || (strlen(key) != 3U)) {
        return false;
    }

    for (i = 0U; i < DEBUG_UART_ARRAY_SIZE(pid_groups); i++) {
        if (key[0] == pid_groups[i].prefix) {
            return DebugUartApplyPidGainCommand(pid_groups[i].pid,
                &key[1], value);
        }
    }

    return false;
}

static bool DebugUartHandleTraceBase(float value)
{
    TraceControlSetBaseSpeed((int32_t) value);
    return true;
}

static bool DebugUartHandleTurnSpeedLimit(float value)
{
    ImuControlSetTurnSpeedLimit((int32_t) value);
    return true;
}

static bool DebugUartHandleTurnTolerance(float value)
{
    ImuControlSetTurnTolerance(value);
    return true;
}

static bool DebugUartHandleStraightBase(float value)
{
    ImuControlSetStraightBaseSpeed((int32_t) value);
    return true;
}

static bool DebugUartHandleStraightSpeedDiffLimit(float value)
{
    ImuControlSetStraightSpeedDiffLimit((int32_t) value);
    return true;
}

static bool DebugUartHandleZdtPositionSpeed(float value)
{
    uint16_t speed_rpm;

    if (!DebugUartFloatToUint16(value, &speed_rpm)) {
        return false;
    }

    debug_zdt_position_speed_rpm = speed_rpm;

    return true;
}

static bool DebugUartHandleZdtAcceleration(float value)
{
    uint8_t acceleration;

    if (!DebugUartFloatToUint8(value, &acceleration)) {
        return false;
    }

    debug_zdt_acceleration = acceleration;

    return true;
}

static bool DebugUartHandleZdtSync(float value)
{
    debug_zdt_sync = (value != 0.0f);

    return true;
}

static bool DebugUartMatchZdtTextCommand(const char* line,
    const char* command, uint8_t* motor_addr)
{
    uint32_t command_len;
    uint32_t i;
    uint32_t addr;
    uint32_t digit;

    if ((line == NULL) || (command == NULL) || (motor_addr == NULL)) {
        return false;
    }

    command_len = (uint32_t) strlen(command);
    if (strncmp(line, command, command_len) != 0) {
        return false;
    }

    if (line[command_len] == '\0') {
        *motor_addr = ZDT_STEPPER_BROADCAST_ADDR;
        return true;
    }

    addr = 0U;
    for (i = command_len; line[i] != '\0'; i++) {
        if (!isdigit((unsigned char) line[i])) {
            return false;
        }
        digit = (uint32_t) (line[i] - '0');
        if (addr > (((uint32_t) UINT8_MAX - digit) / 10U)) {
            return false;
        }
        addr = (addr * 10U) + digit;
    }

    *motor_addr = (uint8_t) addr;

    return true;
}

// 处理 ZDT 步进驱动器无参数文本命令。
static bool DebugUartHandleZdtTextCommand(const char* line)
{
    uint8_t motor_addr;

    if (DebugUartMatchZdtTextCommand(line, "zstop", &motor_addr)) {
        ZdtStepperStop(motor_addr, debug_zdt_sync);
        DebugUartSendOk(line);
        return true;
    }

    if (DebugUartMatchZdtTextCommand(line, "zgo", &motor_addr) ||
        DebugUartMatchZdtTextCommand(line, "zrun", &motor_addr)) {
        ZdtStepperSyncMove(motor_addr);
        DebugUartSendOk(line);
        return true;
    }

    if (DebugUartMatchZdtTextCommand(line, "zclrpos", &motor_addr)) {
        ZdtStepperClearPosition(motor_addr);
        DebugUartSendOk(line);
        return true;
    }

    if (DebugUartMatchZdtTextCommand(line, "zclearstall", &motor_addr)) {
        ZdtStepperClearStallProtection(motor_addr);
        DebugUartSendOk(line);
        return true;
    }

    return false;
}

// 处理 ZDT 步进驱动器带编号赋值命令。
static bool DebugUartHandleZdtNumberedCommand(const char* key,
    uint32_t motor_addr, float value, const char* line)
{
    int16_t speed_rpm;
    int32_t position_pulses;

    if ((strcmp(key, "zspeed") != 0) && (strcmp(key, "zsp") != 0) &&
        (strcmp(key, "zv") != 0) && (strcmp(key, "zpos") != 0) &&
        (strcmp(key, "zabs") != 0) && (strcmp(key, "zrel") != 0) &&
        (strcmp(key, "zen") != 0) && (strcmp(key, "zstop") != 0)) {
        return false;
    }

    if (motor_addr > (uint32_t) UINT8_MAX) {
        DebugUartSendError("zdt_addr_range");
        return true;
    }

    if ((strcmp(key, "zspeed") == 0) || (strcmp(key, "zsp") == 0) ||
        (strcmp(key, "zv") == 0)) {
        if (!DebugUartFloatToInt16(value, &speed_rpm)) {
            DebugUartSendError("zdt_speed_range");
            return true;
        }
        ZdtStepperSetSpeedEx((uint8_t) motor_addr, speed_rpm,
            debug_zdt_acceleration, debug_zdt_sync);
        DebugUartSendOk(line);
        return true;
    }

    if ((strcmp(key, "zpos") == 0) || (strcmp(key, "zabs") == 0)) {
        if (!DebugUartFloatToInt32(value, &position_pulses)) {
            DebugUartSendError("zdt_pos_range");
            return true;
        }
        ZdtStepperMoveAbsolute((uint8_t) motor_addr, position_pulses,
            debug_zdt_position_speed_rpm, debug_zdt_acceleration,
            debug_zdt_sync);
        DebugUartSendOk(line);
        return true;
    }

    if (strcmp(key, "zrel") == 0) {
        if (!DebugUartFloatToInt32(value, &position_pulses)) {
            DebugUartSendError("zdt_pos_range");
            return true;
        }
        ZdtStepperMoveRelative((uint8_t) motor_addr, position_pulses,
            debug_zdt_position_speed_rpm, debug_zdt_acceleration,
            debug_zdt_sync);
        DebugUartSendOk(line);
        return true;
    }

    if (strcmp(key, "zen") == 0) {
        ZdtStepperEnable((uint8_t) motor_addr, value != 0.0f,
            debug_zdt_sync);
        DebugUartSendOk(line);
        return true;
    }

    ZdtStepperStop((uint8_t) motor_addr, debug_zdt_sync);
    DebugUartSendOk(line);

    return true;
}

// 处理只需要写入一个数值的命令。
static bool DebugUartApplyValueCommand(const char* key, float value)
{
    static const DebugUartValueCommand value_commands[] = {
        {"base", DebugUartHandleTraceBase},
        {"turnmax", DebugUartHandleTurnSpeedLimit},
        {"turntol", DebugUartHandleTurnTolerance},
        {"yawbase", DebugUartHandleStraightBase},
        {"yawmax", DebugUartHandleStraightSpeedDiffLimit},
        {"zpspeed", DebugUartHandleZdtPositionSpeed},
        {"zacc", DebugUartHandleZdtAcceleration},
        {"zsync", DebugUartHandleZdtSync}
    };
    uint32_t i;

    for (i = 0U; i < DEBUG_UART_ARRAY_SIZE(value_commands); i++) {
        if (strcmp(key, value_commands[i].key) == 0) {
            return value_commands[i].handler(value);
        }
    }

    return false;
}

// 按文本内容执行一条调试串口命令。
static void DebugUartProcessLine(const char* line)
{
    // 解析并执行一行完整的调试命令。
    char key[16];
    char numbered_key[16];
    uint32_t command_number;
    uint32_t motor_index;
    float value;

    if ((line == NULL) || (line[0] == '\0')) {
        return;
    }

    if ((strcmp(line, "stop") == 0) || (strcmp(line, "STOP") == 0)) {
        ImuControlSetEnabled(false);
        TraceControlSetEnabled(false);
        MotorStopAll();
        ZdtStepperStop(ZDT_STEPPER_BROADCAST_ADDR, false);
        DebugUartSendOk("stop");
        return;
    }

    if (DebugUartHandleZdtTextCommand(line)) {
        return;
    }

    if (!DebugUartParseAssign(line, key, sizeof(key), &value)) {
        DebugUartSendError("bad_format");
        return;
    }

    if (DebugUartApplyPrefixedPidGainCommand(key, value)) {
        DebugUartSendOk(line);
        return;
    }

    if (DebugUartApplyValueCommand(key, value)) {
        DebugUartSendOk(line);
        return;
    }

    if (strcmp(key, "trace") == 0) {
        if (value != 0.0f) {
            ImuControlStop();
        }
        TraceControlSetEnabled(value != 0.0f);
        DebugUartSendOk(line);
        return;
    }

    if (strcmp(key, "turn") == 0) {
        TraceControlSetEnabled(false);
        ImuControlSetEnabled(true);
        if (!ImuControlStartTurn(value)) {
            DebugUartSendError("jy901_not_ready");
            return;
        }
        DebugUartSendOk(line);
        return;
    }

    if ((strcmp(key, "straight") == 0) || (strcmp(key, "yawline") == 0)) {
        TraceControlSetEnabled(false);
        ImuControlSetEnabled(true);
        if (!ImuControlStartStraight((int32_t) value)) {
            DebugUartSendError("jy901_not_ready");
            return;
        }
        DebugUartSendOk(line);
        return;
    }

    if (strcmp(key, "yawtarget") == 0) {
        TraceControlSetEnabled(false);
        ImuControlSetEnabled(true);
        if (!ImuControlStartStraightWithYaw(value, imu_straight_base_speed_counts_per_s)) {
            DebugUartSendError("jy901_not_ready");
            return;
        }
        DebugUartSendOk(line);
        return;
    }

    if (!DebugUartSplitNumberedKey(key, numbered_key,
        sizeof(numbered_key), &command_number)) {
        DebugUartSendError("unknown_cmd");
        return;
    }

    if (DebugUartHandleZdtNumberedCommand(numbered_key, command_number,
        value, line)) {
        return;
    }

    if ((command_number == 0U) || (command_number > 2U)) {
        DebugUartSendError("motor_range");
        return;
    }
    motor_index = command_number - 1U;

    if (DebugUartApplyMotorGainCommand(numbered_key, motor_index, value)) {
        DebugUartSendOk(line);
        return;
    }

    if ((strcmp(numbered_key, "speed") == 0) ||
        (strcmp(numbered_key, "target") == 0) ||
        (strcmp(numbered_key, "sp") == 0)) {
        if (trace_control_enabled) {
            DebugUartSendError("trace_enabled");
            return;
        }
        if (imu_control_mode != IMU_CONTROL_MODE_IDLE) {
            DebugUartSendError("imu_active");
            return;
        }

        motor_target_speed_counts_per_s[motor_index] = (int32_t) value;
        motor_closed_loop_enabled[motor_index] = true;
        DebugUartSendOk(line);
        return;
    }

    DebugUartSendError("unknown_cmd");
}

// 初始化调试串口的收发状态和接收中断。
void DebugUartInit(void)
{
    // 清空调试串口状态并开启接收中断。
    uint32_t i;

    debug_var_count = 0U;
    for (i = 0; i < DEBUG_UART_CH_MAX; i++) {
        debug_vars[i] = 0;
    }
    debug_rx_index = 0U;
    debug_cmd_ready = false;
    debug_rx_overflow = false;
    debug_zdt_position_speed_rpm = DEBUG_UART_ZDT_DEFAULT_POS_SPEED_RPM;
    debug_zdt_acceleration = ZDT_STEPPER_DEFAULT_ACCEL;
    debug_zdt_sync = false;

    DL_UART_Main_enableInterrupt(UART_Debug_INST,
        DL_UART_MAIN_INTERRUPT_RX |
        DL_UART_MAIN_INTERRUPT_OVERRUN_ERROR |
        DL_UART_MAIN_INTERRUPT_FRAMING_ERROR |
        DL_UART_MAIN_INTERRUPT_PARITY_ERROR);
    NVIC_EnableIRQ(UART_Debug_INST_INT_IRQN);
}

// 绑定一个需要通过调试串口输出的通道变量。
void DebugUartSetChannel(uint32_t channel, const volatile float* value)
{
    // 绑定指定通道到外部浮点变量。
    if (channel >= DEBUG_UART_CH_MAX) {
        return;
    }

    debug_vars[channel] = value;
}

// 设置调试串口周期发送的通道数量。
void DebugUartSetChannelCount(uint32_t count)
{
    // 限制并保存周期发送通道数量。
    if (count > DEBUG_UART_CH_MAX) {
        count = DEBUG_UART_CH_MAX;
    }

    debug_var_count = count;
}

// 按当前通道配置发送一帧调试数据。
void DebugUartSend(void)
{
    // 将当前配置的通道值格式化后发送。
    uint32_t i;
    int len;
    int offset;
    float value;

    offset = snprintf(debug_uart_buf, sizeof(debug_uart_buf), "channels: ");
    if (offset <= 0) {
        return;
    }

    for (i = 0; i < debug_var_count; i++) {
        value = 0.0f;
        if (debug_vars[i] != 0) {
            value = *debug_vars[i];
        }

        len = snprintf(&debug_uart_buf[offset],
            sizeof(debug_uart_buf) - (uint32_t) offset,
            (i + 1U < debug_var_count) ? "%.6f," : "%.6f\n",
            value);
        if (len <= 0) {
            return;
        }

        offset += len;
        if ((uint32_t) offset >= sizeof(debug_uart_buf)) {
            debug_uart_buf[sizeof(debug_uart_buf) - 2U] = '\n';
            debug_uart_buf[sizeof(debug_uart_buf) - 1U] = '\0';
            break;
        }
    }

    DebugUartSendString(debug_uart_buf);
}

// 判断当前是否有待处理的调试串口命令。
bool DebugUartCommandPending(void)
{
    // 返回是否存在待处理命令或接收溢出。
    return debug_cmd_ready || debug_rx_overflow;
}

// 处理已经收到的一整行文本调试命令。
void DebugUartProcessCommands(void)
{
    // 在主循环中处理接收完成的文本命令。
    uint32_t i;

    if (debug_rx_overflow) {
        debug_rx_overflow = false;
        debug_rx_index = 0U;
        DebugUartSendError("overflow");
    }

    if (!debug_cmd_ready) {
        return;
    }

    for (i = 0U; i < DEBUG_UART_RX_BUF_LEN; i++) {
        debug_cmd_buf[i] = (char) debug_rx_buf[i];
        if (debug_cmd_buf[i] == '\0') {
            break;
        }
    }
    debug_cmd_buf[DEBUG_UART_RX_BUF_LEN - 1U] = '\0';
    debug_cmd_ready = false;

    DebugUartTrim(debug_cmd_buf);
    DebugUartProcessLine(debug_cmd_buf);
}

// 处理调试串口接收和错误中断。
void UART_Debug_INST_IRQHandler(void)
{
    // 处理调试串口接收字节和错误状态。
    DL_UART_IIDX pending;
    uint8_t data;

    pending = DL_UART_Main_getPendingInterrupt(UART_Debug_INST);
    switch (pending) {
        case DL_UART_MAIN_IIDX_RX:
            data = DL_UART_Main_receiveData(UART_Debug_INST);
            if (debug_cmd_ready) {
                break;
            }

            if ((data == '\r') || (data == '\n')) {
                if (debug_rx_index > 0U) {
                    debug_rx_buf[debug_rx_index] = '\0';
                    debug_cmd_ready = true;
                    debug_rx_index = 0U;
                }
                break;
            }

            if (debug_rx_index >= (DEBUG_UART_RX_BUF_LEN - 1U)) {
                debug_rx_overflow = true;
                debug_rx_index = 0U;
                break;
            }

            debug_rx_buf[debug_rx_index++] = (char) data;
            break;
        case DL_UART_MAIN_IIDX_OVERRUN_ERROR:
        case DL_UART_MAIN_IIDX_FRAMING_ERROR:
        case DL_UART_MAIN_IIDX_PARITY_ERROR:
            (void) DL_UART_Main_receiveData(UART_Debug_INST);
            debug_rx_index = 0U;
            debug_rx_overflow = false;
            break;
        default:
            break;
    }
}
