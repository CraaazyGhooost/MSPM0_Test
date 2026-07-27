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

#define DEBUG_UART_RX_BUF_LEN  64U
#define DEBUG_UART_ARRAY_SIZE(array) \
    (sizeof(array) / sizeof((array)[0]))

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

// 按文本内容执行一条调试串口命令。
static void DebugUartProcessLine(const char* line);
// 把 kp/ki/kd 指令直接写入指定电机的速度环 PID 参数。
static bool DebugUartApplyMotorGainCommand(const char* key,
    uint32_t motor_index, float value);
// 把带前缀的 PID 调参命令写入对应控制环。
static bool DebugUartApplyPrefixedPidGainCommand(const char* key, float value);
// 处理只需要写入一个数值的命令。
static bool DebugUartApplyValueCommand(const char* key, float value);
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

// 处理只需要写入一个数值的命令。
static bool DebugUartApplyValueCommand(const char* key, float value)
{
    static const DebugUartValueCommand value_commands[] = {
        {"base", DebugUartHandleTraceBase},
        {"turnmax", DebugUartHandleTurnSpeedLimit},
        {"turntol", DebugUartHandleTurnTolerance},
        {"yawbase", DebugUartHandleStraightBase},
        {"yawmax", DebugUartHandleStraightSpeedDiffLimit}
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
    uint32_t motor_index;
    uint32_t key_len;
    float value;

    if ((line == NULL) || (line[0] == '\0')) {
        return;
    }

    if ((strcmp(line, "stop") == 0) || (strcmp(line, "STOP") == 0)) {
        ImuControlSetEnabled(false);
        TraceControlSetEnabled(false);
        MotorStopAll();
        DebugUartSendOk("stop");
        return;
    }

    if (!DebugUartParseAssign(line, key, sizeof(key), &value)) {
        DebugUartSendError("bad_format");
        return;
    }

    key_len = (uint32_t) strlen(key);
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

    if ((key_len < 2U) || !isdigit((unsigned char) key[key_len - 1U])) {
        DebugUartSendError("unknown_cmd");
        return;
    }

    motor_index = (uint32_t) (key[key_len - 1U] - '1');
    key[key_len - 1U] = '\0';
    if (motor_index >= 2U) {
        DebugUartSendError("motor_range");
        return;
    }

    if (DebugUartApplyMotorGainCommand(key, motor_index, value)) {
        DebugUartSendOk(line);
        return;
    }

    if ((strcmp(key, "speed") == 0) || (strcmp(key, "target") == 0) || (strcmp(key, "sp") == 0)) {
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
