/*
 * 模块名称：寻迹位置环控制实现
 * 功能说明：
 * - 使用灰度传感器黑线偏移量做位置环闭环。
 * - 位置环输出作为左右电机速度目标的差值，实现差速转向。
 */
#include "trace_control.h"

#include "gray_sensor.h"
#include "motor.h"

#define TRACE_BASE_SPEED_COUNTS_PER_S       (2000)
#define TRACE_POSITION_PID_KP               (0.4f)
#define TRACE_POSITION_PID_KI               (0.0f)
#define TRACE_POSITION_PID_KD               (0.0f)
#define TRACE_POSITION_PID_MAX_INT          (3000.0f)
#define TRACE_SPEED_DIFF_MAX_COUNTS_PER_S   (1600.0f)
#define TRACE_LEFT_MOTOR_INDEX              0U
#define TRACE_RIGHT_MOTOR_INDEX             1U

volatile PID trace_position_pid;
volatile bool trace_control_enabled;
volatile int32_t trace_base_speed_counts_per_s;
volatile int32_t trace_speed_diff_counts_per_s;

static int32_t TraceControlFloatToInt(float value)
{
    if (value >= 0.0f) {
        return (int32_t) (value + 0.5f);
    }

    return (int32_t) (value - 0.5f);
}

static void TraceControlApplySpeedTarget(int32_t speed_diff_counts_per_s)
{
    int32_t left_target;
    int32_t right_target;

    trace_speed_diff_counts_per_s = speed_diff_counts_per_s;

    left_target = trace_base_speed_counts_per_s -
        (speed_diff_counts_per_s / 2);
    right_target = left_target + speed_diff_counts_per_s;

    motor_target_speed_counts_per_s[TRACE_LEFT_MOTOR_INDEX] = left_target;
    motor_target_speed_counts_per_s[TRACE_RIGHT_MOTOR_INDEX] = right_target;
    motor_closed_loop_enabled[TRACE_LEFT_MOTOR_INDEX] = true;
    motor_closed_loop_enabled[TRACE_RIGHT_MOTOR_INDEX] = true;
}

// 初始化寻迹位置环参数和目标速度。
void TraceControlInit(void)
{
    trace_control_enabled = true;
    trace_base_speed_counts_per_s = TRACE_BASE_SPEED_COUNTS_PER_S;
    trace_speed_diff_counts_per_s = 0;
    PIDInit(&trace_position_pid,
        TRACE_POSITION_PID_KP,
        TRACE_POSITION_PID_KI,
        TRACE_POSITION_PID_KD,
        TRACE_POSITION_PID_MAX_INT,
        TRACE_SPEED_DIFF_MAX_COUNTS_PER_S);
    TraceControlApplySpeedTarget(0);
}

// 根据最新灰度传感器偏移量更新左右电机目标速度。
void TraceControlUpdate(void)
{
    int32_t line_offset;
    float speed_diff;

    if (!trace_control_enabled) {
        PIDReset(&trace_position_pid);
        trace_speed_diff_counts_per_s = 0;
        return;
    }

    if (!GraySensorLineDetected()) {
        PIDReset(&trace_position_pid);
        TraceControlApplySpeedTarget(0);
        return;
    }

    line_offset = GraySensorGetLineOffset();
    PIDSetTarget(&trace_position_pid, 0.0f);
    PIDSetActual(&trace_position_pid, (float) line_offset);
    speed_diff = PIDCalculate(&trace_position_pid);

    TraceControlApplySpeedTarget(TraceControlFloatToInt(speed_diff));
}

// 设置基础前进速度。
void TraceControlSetBaseSpeed(int32_t speed_counts_per_s)
{
    trace_base_speed_counts_per_s = speed_counts_per_s;
    if (trace_control_enabled) {
        TraceControlApplySpeedTarget(trace_speed_diff_counts_per_s);
    }
}

// 使能或关闭寻迹位置环。
void TraceControlSetEnabled(bool enabled)
{
    trace_control_enabled = enabled;
    PIDReset(&trace_position_pid);
    trace_speed_diff_counts_per_s = 0;

    if (enabled) {
        TraceControlApplySpeedTarget(0);
    }
}
