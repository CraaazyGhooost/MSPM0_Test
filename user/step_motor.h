/*
 * 双路步进电机 STEP/DIR 控制接口。
 * speed_pps 的绝对值是 STEP 频率，正负号决定 DIR 高低电平。
 */
#ifndef STEP_MOTOR_H
#define STEP_MOTOR_H

#include <stdbool.h>
#include <stdint.h>

#define STEP_MOTOR_COUNT        (2U)

extern volatile int32_t step_motor_target_speed_pps[STEP_MOTOR_COUNT];
extern volatile int32_t step_motor_actual_speed_pps[STEP_MOTOR_COUNT];
extern volatile bool step_motor_enabled[STEP_MOTOR_COUNT];

// 初始化步进电机 PWM 输出和方向状态。
void StepMotorInit(void);
// 两路使用独立 PWM，保留该接口给旧调用方。
bool StepMotorCanApplySpeeds(int32_t motor0_speed_pps,
    int32_t motor1_speed_pps);
// 设置指定步进电机速度，单位 pps，正负号表示方向。
bool StepMotorSetSpeed(uint32_t motor_index, int32_t speed_pps);
// 同时设置两路步进电机速度，单位 pps，正负号表示方向。
bool StepMotorSetSpeeds(int32_t motor0_speed_pps, int32_t motor1_speed_pps);
// 停止指定步进电机输出。
void StepMotorStop(uint32_t motor_index);
// 停止全部步进电机输出。
void StepMotorStopAll(void);
// 读取当前 SysConfig 时钟下可设置的最大脉冲频率。
uint32_t StepMotorGetMaxSpeedPps(void);
// 读取指定电机当前 SysConfig 时钟下可设置的最大脉冲频率。
uint32_t StepMotorGetMaxSpeedPpsForMotor(uint32_t motor_index);
// 读取 0 号步进电机当前实际脉冲频率。
uint32_t StepMotorGetSharedSpeedPps(void);

#endif /* STEP_MOTOR_H */
