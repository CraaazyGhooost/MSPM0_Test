/*
 * 模块名称：电机速度环控制接口
 * 功能说明：
 * - 声明双路电机的测速、目标速度控制和 PID 参数管理接口。
 * - 向外提供反馈读取、停机和在线调参能力。
 *
 * 对外接口：
 * - MotorInit()：初始化电机控制模块。
 * - MotorTick1ms()：执行 1ms 周期更新。
 * - MotorStopAll()：停止全部电机输出。
 *
 * 调用流程：
 * 1. 初始化阶段调用 MotorInit()。
 * 2. 在 1ms 周期调度中调用 MotorTick1ms()。
 * 3. 运行过程中直接写目标速度、闭环使能和 motor_speed_pid 内的 PID 参数。
 * 4. 调试或显示时直接读取 motor_* 全局变量。
 *
 * 注意事项：
 * - 本模块默认使用 SysConfig 配好的 Motor 组 PWM 和编码器 GPIO 中断。
 * - Motor 组前两个 PWM 通道控制 0 号电机，后两个 PWM 通道控制 1 号电机。
 * - motor_index 从 0 开始，当前工程中 0 和 1 分别对应两路电机。
 */
#ifndef MOTOR_H
#define MOTOR_H

#include <stdint.h>
#include <stdbool.h>

#include "pid.h"

extern volatile int32_t motor_position_count[2];
extern volatile int32_t motor_speed_counts_per_s[2];
extern volatile float motor_line_speed_mps[2];
extern volatile int32_t motor_target_speed_counts_per_s[2];
extern volatile int32_t motor_pwm_output[2];
extern volatile bool motor_closed_loop_enabled[2];
extern volatile PID motor_speed_pid[2];

// 初始化电机测速和速度环控制模块。
void MotorInit(void);
// 每 1ms 更新一次电机测速和速度环输出。
void MotorTick1ms(void);
// 让所有电机立即停止输出。
void MotorStopAll(void);

#endif /* MOTOR_H */
