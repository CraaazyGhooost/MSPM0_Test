/*
 * 模块名称：通用 PID 控制器实现
 * 功能说明：
 * - 实现一个简单直接的位置式 PID 控制器。
 * - 提供初始化、目标值设置、反馈值设置、误差清零和输出计算功能。
 *
 * 对外接口：
 * - PIDInit()：初始化参数。
 * - PIDReset()：清空误差和输出。
 * - PIDSetTarget()：写入目标值。
 * - PIDSetActual()：写入反馈值。
 * - PIDCalculate()：返回一次新的控制输出。
 *
 * 调用流程：
 * 1. 初始化 PID 参数。
 * 2. 每轮运算前设置目标值和实际值。
 * 3. 调用 PIDCalculate() 获取控制量。
 *
 * 注意事项：
 * - 当前实现采用位置式 PID。
 * - 如果更换控制对象，外部应重新整定 kp、ki、kd。
 */
#include "pid.h"

// 按给定参数初始化一个 PID 控制器。
void PIDInit(volatile PID* pid, float kp, float ki, float kd,
    float max_inti, float max_control)
{
    // 写入 PID 参数并清空运行状态。
    pid->actual = 0.0f;
    pid->target = 0.0f;
    pid->err = 0.0f;
    pid->err_last = 0.0f;
    pid->err_diff = 0.0f;
    pid->err_inti = 0.0f;
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
    pid->max_inti = max_inti;
    pid->max_control = max_control;
    pid->control = 0.0f;
}

// 清空 PID 的误差累计和当前输出。
void PIDReset(volatile PID* pid)
{
    // 清空误差、积分和当前控制输出。
    pid->err = 0.0f;
    pid->err_last = 0.0f;
    pid->err_diff = 0.0f;
    pid->err_inti = 0.0f;
    pid->control = 0.0f;
}

// 设置 PID 控制器的目标值。
void PIDSetTarget(volatile PID* pid, float target)
{
    // 更新 PID 的目标值。
    pid->target = target;
}

// 设置 PID 控制器的实际反馈值。
void PIDSetActual(volatile PID* pid, float actual)
{
    // 更新 PID 的实际反馈值。
    pid->actual = actual;
}

// 根据目标值和实际值计算一次新的控制输出。
float PIDCalculate(volatile PID* pid){
    // 根据当前目标和反馈计算 PID 输出。
    pid->err = pid->target - pid->actual;
    pid->err_diff = pid->err - pid->err_last;
    pid->err_inti += pid->err;
    pid->err_last = pid->err;

    if(pid->err_inti > pid->max_inti) pid->err_inti = pid->max_inti;
    if(pid->err_inti < -pid->max_inti) pid->err_inti = -pid->max_inti;

    pid->control = pid->kp * pid->err + pid->ki * pid->err_inti + pid->kd * pid->err_diff;

    if(pid->control > pid->max_control) pid->control = pid->max_control;
    if(pid->control < -pid->max_control) pid->control = -pid->max_control;

    return pid->control;
}
