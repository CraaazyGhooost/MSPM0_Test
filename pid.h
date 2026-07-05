/*
 * 模块名称：通用 PID 控制器接口
 * 功能说明：
 * - 声明一个通用 PID 控制器的数据结构和基础运算接口。
 * - 可用于速度环、位置环或其他闭环控制场景。
 *
 * 对外接口：
 * - PIDInit()：初始化 PID 参数、运行状态和限幅。
 * - PIDReset()：清零误差和输出。
 * - PIDSetTarget()：设置目标值。
 * - PIDSetActual()：设置实际反馈值。
 * - PIDCalculate()：计算新的控制输出。
 *
 * 调用流程：
 * 1. 先调用 PIDInit()。
 * 2. 每轮控制前设置 target 和 actual。
 * 3. 调用 PIDCalculate() 得到控制量。
 * 4. 需要时调用 PIDReset() 清空内部状态。
 *
 * 注意事项：
 * - 该模块只负责 PID 数学计算，不直接控制任何硬件。
 * - 积分限幅和输出限幅都在本模块内部完成。
 */
#ifndef __PID_H__
#define __PID_H__

typedef struct{
    float actual, target;
    float err, err_last;
    float err_diff, err_inti;
    float kp, ki, kd;
    float max_inti, max_control;
    float control;
}PID;

// 按给定参数初始化一个 PID 控制器。
void PIDInit(volatile PID* pid, float kp, float ki, float kd,
    float max_inti, float max_control);
// 清空 PID 的误差累计和当前输出。
void PIDReset(volatile PID* pid);
// 根据目标值和实际值计算一次新的控制输出。
float PIDCalculate(volatile PID* pid);
// 设置 PID 控制器的目标值。
void PIDSetTarget(volatile PID* pid, float target);
// 设置 PID 控制器的实际反馈值。
void PIDSetActual(volatile PID* pid, float actual);

#endif
