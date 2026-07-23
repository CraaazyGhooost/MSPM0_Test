/*
 * 模块名称：IMU 姿态闭环控制实现
 * 功能说明：
 * - 原地转弯模式：启动时记录 JY901 当前 yaw，通过 yaw 增量累计相对转角。
 * - 直线保持模式：以指定 yaw 或启动时 yaw 为目标方向，PID 输出左右轮差速。
 * - 两种模式都把目标速度写入电机速度环，由 motor 模块完成内环控制。
 */
#include "imu_control.h"

#include "jy901.h"
#include "motor.h"

#define IMU_TURN_PID_KP                           (35.0f)
#define IMU_TURN_PID_KI                           (0.0f)
#define IMU_TURN_PID_KD                           (0.0f)
#define IMU_TURN_PID_MAX_INT                      (1000.0f)
#define IMU_TURN_SPEED_MAX_COUNTS_PER_S           (1600)
#define IMU_TURN_TOLERANCE_DEG                    (2.0f)
#define IMU_STRAIGHT_PID_KP                       (30.0f)
#define IMU_STRAIGHT_PID_KI                       (0.0f)
#define IMU_STRAIGHT_PID_KD                       (0.0f)
#define IMU_STRAIGHT_PID_MAX_INT                  (1000.0f)
#define IMU_STRAIGHT_BASE_SPEED_COUNTS_PER_S      (2000)
#define IMU_STRAIGHT_DIFF_MAX_COUNTS_PER_S        (1200)
#define IMU_LEFT_MOTOR_INDEX                      0U
#define IMU_RIGHT_MOTOR_INDEX                     1U
#define IMU_TURN_LEFT_SPEED_SIGN                  (1)
#define IMU_TURN_RIGHT_SPEED_SIGN                 (-1)
#define IMU_STRAIGHT_SPEED_DIFF_SIGN              (1)

volatile PID imu_turn_angle_pid;
volatile PID imu_straight_yaw_pid;
volatile bool imu_control_enabled;
volatile ImuControlMode imu_control_mode;
volatile bool imu_turn_reached;
volatile float imu_turn_target_deg;
volatile float imu_turn_current_deg;
volatile float imu_turn_error_deg;
volatile float imu_turn_start_yaw_deg;
volatile float imu_current_yaw_deg;
volatile float imu_turn_tolerance_deg;
volatile int32_t imu_turn_speed_counts_per_s;
volatile int32_t imu_turn_speed_max_counts_per_s;
volatile float imu_straight_target_yaw_deg;
volatile float imu_straight_error_deg;
volatile int32_t imu_straight_base_speed_counts_per_s;
volatile int32_t imu_straight_speed_diff_counts_per_s;
volatile int32_t imu_straight_speed_diff_max_counts_per_s;

static float imu_turn_last_yaw_deg;

static float ImuControlAbs(float value)
{
    return value < 0 ? -value : value;
}

static int32_t ImuControlAbsInt32(int32_t value)
{
    return value < 0 ? -value : value;
}

static int32_t ImuControlFloatToInt(float value)
{
    if (value >= 0.0f) {
        return (int32_t) (value + 0.5f);
    }

    return (int32_t) (value - 0.5f);
}

static float ImuControlNormalizeDelta(float angle_deg)
{
    while (angle_deg > 180.0f) {
        angle_deg -= 360.0f;
    }
    while (angle_deg <= -180.0f) {
        angle_deg += 360.0f;
    }

    return angle_deg;
}

static bool ImuControlReadYaw(float* yaw_deg)
{
    Jy901Data jy901_data;

    if ((yaw_deg == 0) || !Jy901ReadData(&jy901_data)) {
        return false;
    }

    *yaw_deg = jy901_data.yaw_deg;

    return true;
}

static void ImuControlApplyTurnSpeedTarget(int32_t speed_counts_per_s)
{
    imu_turn_speed_counts_per_s = speed_counts_per_s;
    imu_straight_speed_diff_counts_per_s = 0;

    motor_target_speed_counts_per_s[IMU_LEFT_MOTOR_INDEX] =
        IMU_TURN_LEFT_SPEED_SIGN * speed_counts_per_s;
    motor_target_speed_counts_per_s[IMU_RIGHT_MOTOR_INDEX] =
        IMU_TURN_RIGHT_SPEED_SIGN * speed_counts_per_s;
    motor_closed_loop_enabled[IMU_LEFT_MOTOR_INDEX] = true;
    motor_closed_loop_enabled[IMU_RIGHT_MOTOR_INDEX] = true;
}

static void ImuControlApplyStraightSpeedTarget(int32_t speed_diff_counts_per_s)
{
    int32_t left_target;
    int32_t right_target;

    imu_turn_speed_counts_per_s = 0;
    imu_straight_speed_diff_counts_per_s = speed_diff_counts_per_s;

    left_target = imu_straight_base_speed_counts_per_s -
        (speed_diff_counts_per_s / 2);
    right_target = left_target + speed_diff_counts_per_s;

    motor_target_speed_counts_per_s[IMU_LEFT_MOTOR_INDEX] = left_target;
    motor_target_speed_counts_per_s[IMU_RIGHT_MOTOR_INDEX] = right_target;
    motor_closed_loop_enabled[IMU_LEFT_MOTOR_INDEX] = true;
    motor_closed_loop_enabled[IMU_RIGHT_MOTOR_INDEX] = true;
}

static void ImuControlApplyStopTarget(void)
{
    imu_turn_speed_counts_per_s = 0;
    imu_straight_speed_diff_counts_per_s = 0;

    motor_target_speed_counts_per_s[IMU_LEFT_MOTOR_INDEX] = 0;
    motor_target_speed_counts_per_s[IMU_RIGHT_MOTOR_INDEX] = 0;
    motor_closed_loop_enabled[IMU_LEFT_MOTOR_INDEX] = true;
    motor_closed_loop_enabled[IMU_RIGHT_MOTOR_INDEX] = true;
}

static void ImuControlFinishTurn(bool reached)
{
    imu_control_mode = IMU_CONTROL_MODE_IDLE;
    imu_turn_reached = reached;
    PIDReset(&imu_turn_angle_pid);
    ImuControlApplyStopTarget();
}

static void ImuControlRunTurnLoop(float yaw_deg)
{
    float yaw_delta_deg;
    float speed_counts_per_s;

    yaw_delta_deg = ImuControlNormalizeDelta(yaw_deg - imu_turn_last_yaw_deg);
    imu_turn_last_yaw_deg = yaw_deg;
    imu_current_yaw_deg = yaw_deg;
    imu_turn_current_deg += yaw_delta_deg;
    imu_turn_error_deg = imu_turn_target_deg - imu_turn_current_deg;

    if (ImuControlAbs(imu_turn_error_deg) <= imu_turn_tolerance_deg) {
        ImuControlFinishTurn(true);
        return;
    }

    PIDSetTarget(&imu_turn_angle_pid, imu_turn_target_deg);
    PIDSetActual(&imu_turn_angle_pid, imu_turn_current_deg);
    speed_counts_per_s = PIDCalculate(&imu_turn_angle_pid);

    ImuControlApplyTurnSpeedTarget(ImuControlFloatToInt(speed_counts_per_s));
}

static void ImuControlRunStraightLoop(float yaw_deg)
{
    float speed_diff_counts_per_s;

    imu_current_yaw_deg = yaw_deg;
    imu_straight_error_deg = ImuControlNormalizeDelta(
        imu_straight_target_yaw_deg - yaw_deg);

    PIDSetTarget(&imu_straight_yaw_pid, 0.0f);
    PIDSetActual(&imu_straight_yaw_pid, -imu_straight_error_deg);
    speed_diff_counts_per_s = PIDCalculate(&imu_straight_yaw_pid);
    speed_diff_counts_per_s *= (float) IMU_STRAIGHT_SPEED_DIFF_SIGN;

    ImuControlApplyStraightSpeedTarget(
        ImuControlFloatToInt(speed_diff_counts_per_s));
}

// 初始化 IMU 姿态闭环参数。
void ImuControlInit(void)
{
    imu_control_enabled = true;
    imu_control_mode = IMU_CONTROL_MODE_IDLE;
    imu_turn_reached = false;
    imu_turn_target_deg = 0.0f;
    imu_turn_current_deg = 0.0f;
    imu_turn_error_deg = 0.0f;
    imu_turn_start_yaw_deg = 0.0f;
    imu_current_yaw_deg = 0.0f;
    imu_turn_last_yaw_deg = 0.0f;
    imu_turn_tolerance_deg = IMU_TURN_TOLERANCE_DEG;
    imu_turn_speed_counts_per_s = 0;
    imu_turn_speed_max_counts_per_s = IMU_TURN_SPEED_MAX_COUNTS_PER_S;
    imu_straight_target_yaw_deg = 0.0f;
    imu_straight_error_deg = 0.0f;
    imu_straight_base_speed_counts_per_s = IMU_STRAIGHT_BASE_SPEED_COUNTS_PER_S;
    imu_straight_speed_diff_counts_per_s = 0;
    imu_straight_speed_diff_max_counts_per_s = IMU_STRAIGHT_DIFF_MAX_COUNTS_PER_S;

    PIDInit(&imu_turn_angle_pid,
        IMU_TURN_PID_KP,
        IMU_TURN_PID_KI,
        IMU_TURN_PID_KD,
        IMU_TURN_PID_MAX_INT,
        (float) imu_turn_speed_max_counts_per_s);
    PIDInit(&imu_straight_yaw_pid,
        IMU_STRAIGHT_PID_KP,
        IMU_STRAIGHT_PID_KI,
        IMU_STRAIGHT_PID_KD,
        IMU_STRAIGHT_PID_MAX_INT,
        (float) imu_straight_speed_diff_max_counts_per_s);
}

// 指定相对转弯角度并启动原地转弯，单位 deg，正负号决定转弯方向。
bool ImuControlStartTurn(float angle_deg)
{
    float yaw_deg;

    imu_control_enabled = true;
    if (!ImuControlReadYaw(&yaw_deg)) {
        imu_control_mode = IMU_CONTROL_MODE_IDLE;
        imu_turn_reached = false;
        imu_turn_error_deg = angle_deg;
        PIDReset(&imu_turn_angle_pid);
        return false;
    }

    PIDReset(&imu_turn_angle_pid);
    PIDReset(&imu_straight_yaw_pid);
    imu_turn_target_deg = angle_deg;
    imu_turn_current_deg = 0.0f;
    imu_turn_error_deg = angle_deg;
    imu_turn_start_yaw_deg = yaw_deg;
    imu_current_yaw_deg = yaw_deg;
    imu_turn_last_yaw_deg = yaw_deg;
    imu_straight_error_deg = 0.0f;
    imu_control_mode = IMU_CONTROL_MODE_TURN;
    imu_turn_reached = false;

    ImuControlRunTurnLoop(yaw_deg);

    return true;
}

// 以当前 yaw 为目标方向启动直线行驶。
bool ImuControlStartStraight(int32_t base_speed_counts_per_s)
{
    float yaw_deg;

    if (!ImuControlReadYaw(&yaw_deg)) {
        imu_control_mode = IMU_CONTROL_MODE_IDLE;
        PIDReset(&imu_straight_yaw_pid);
        return false;
    }

    return ImuControlStartStraightWithYaw(yaw_deg, base_speed_counts_per_s);
}

// 指定目标 yaw 并启动直线行驶。
bool ImuControlStartStraightWithYaw(float target_yaw_deg, int32_t base_speed_counts_per_s)
{
    float yaw_deg;

    imu_control_enabled = true;
    if (!ImuControlReadYaw(&yaw_deg)) {
        imu_control_mode = IMU_CONTROL_MODE_IDLE;
        PIDReset(&imu_straight_yaw_pid);
        return false;
    }

    PIDReset(&imu_turn_angle_pid);
    PIDReset(&imu_straight_yaw_pid);
    imu_straight_target_yaw_deg = ImuControlNormalizeDelta(target_yaw_deg);
    imu_straight_base_speed_counts_per_s = base_speed_counts_per_s;
    imu_turn_reached = false;
    imu_turn_error_deg = 0.0f;
    imu_control_mode = IMU_CONTROL_MODE_STRAIGHT;

    ImuControlRunStraightLoop(yaw_deg);

    return true;
}

// 根据 JY901 最新 yaw 更新当前 IMU 控制模式下的左右电机目标速度。
void ImuControlUpdate(void)
{
    float yaw_deg;

    if (!imu_control_enabled) {
        PIDReset(&imu_turn_angle_pid);
        PIDReset(&imu_straight_yaw_pid);
        imu_control_mode = IMU_CONTROL_MODE_IDLE;
        imu_turn_reached = false;
        imu_turn_speed_counts_per_s = 0;
        imu_straight_speed_diff_counts_per_s = 0;
        return;
    }

    if (imu_control_mode == IMU_CONTROL_MODE_IDLE) {
        PIDReset(&imu_turn_angle_pid);
        PIDReset(&imu_straight_yaw_pid);
        imu_turn_speed_counts_per_s = 0;
        imu_straight_speed_diff_counts_per_s = 0;
        return;
    }

    if (!ImuControlReadYaw(&yaw_deg)) {
        ImuControlStop();
        return;
    }

    if (imu_control_mode == IMU_CONTROL_MODE_TURN) {
        ImuControlRunTurnLoop(yaw_deg);
    } else if (imu_control_mode == IMU_CONTROL_MODE_STRAIGHT) {
        ImuControlRunStraightLoop(yaw_deg);
    }
}

// 停止 IMU 控制并清零两轮目标速度。
void ImuControlStop(void)
{
    imu_control_mode = IMU_CONTROL_MODE_IDLE;
    imu_turn_reached = false;
    imu_turn_error_deg = 0.0f;
    imu_straight_error_deg = 0.0f;
    imu_turn_speed_counts_per_s = 0;
    imu_straight_speed_diff_counts_per_s = 0;
    PIDReset(&imu_turn_angle_pid);
    PIDReset(&imu_straight_yaw_pid);
    ImuControlApplyStopTarget();
}

// 使能或关闭 IMU 姿态闭环。
void ImuControlSetEnabled(bool enabled)
{
    imu_control_enabled = enabled;
    if (!enabled) {
        ImuControlStop();
    }
}

// 设置原地转弯输出速度限幅，单位 counts/s。
void ImuControlSetTurnSpeedLimit(int32_t speed_counts_per_s)
{
    speed_counts_per_s = ImuControlAbsInt32(speed_counts_per_s);
    imu_turn_speed_max_counts_per_s = speed_counts_per_s;
    imu_turn_angle_pid.max_control = (float) speed_counts_per_s;
}

// 设置原地转弯到达目标的角度误差阈值，单位 deg。
void ImuControlSetTurnTolerance(float tolerance_deg)
{
    imu_turn_tolerance_deg = ImuControlAbs(tolerance_deg);
}

// 设置直线 yaw PID 的基础前进速度，单位 counts/s。
void ImuControlSetStraightBaseSpeed(int32_t speed_counts_per_s)
{
    imu_straight_base_speed_counts_per_s = speed_counts_per_s;
    if (imu_control_mode == IMU_CONTROL_MODE_STRAIGHT) {
        ImuControlApplyStraightSpeedTarget(imu_straight_speed_diff_counts_per_s);
    }
}

// 设置直线 yaw PID 输出差速限幅，单位 counts/s。
void ImuControlSetStraightSpeedDiffLimit(int32_t speed_diff_counts_per_s)
{
    speed_diff_counts_per_s = ImuControlAbsInt32(speed_diff_counts_per_s);
    imu_straight_speed_diff_max_counts_per_s = speed_diff_counts_per_s;
    imu_straight_yaw_pid.max_control = (float) speed_diff_counts_per_s;
}

// 判断原地转弯是否正在执行。
bool ImuControlTurnIsActive(void)
{
    return imu_control_mode == IMU_CONTROL_MODE_TURN;
}

// 判断 yaw 直线控制是否正在执行。
bool ImuControlStraightIsActive(void)
{
    return imu_control_mode == IMU_CONTROL_MODE_STRAIGHT;
}

// 判断上一轮原地转弯是否到达目标角度。
bool ImuControlTurnIsReached(void)
{
    return imu_turn_reached;
}
