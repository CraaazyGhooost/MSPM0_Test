/*
 * 模块名称：IMU 姿态闭环控制接口
 * 功能说明：
 * - 使用 JY901 yaw 姿态角实现原地转弯角度环。
 * - 使用 JY901 yaw 姿态角实现直线保持方向控制。
 * - 控制输出直接写入左右电机速度环目标。
 */
#ifndef IMU_CONTROL_H
#define IMU_CONTROL_H

#include <stdbool.h>
#include <stdint.h>

#include "pid.h"

typedef enum {
    IMU_CONTROL_MODE_IDLE = 0,
    IMU_CONTROL_MODE_TURN,
    IMU_CONTROL_MODE_STRAIGHT
} ImuControlMode;

extern volatile PID imu_turn_angle_pid;
extern volatile PID imu_straight_yaw_pid;
extern volatile bool imu_control_enabled;
extern volatile ImuControlMode imu_control_mode;
extern volatile bool imu_turn_reached;
extern volatile float imu_turn_target_deg;
extern volatile float imu_turn_current_deg;
extern volatile float imu_turn_error_deg;
extern volatile float imu_turn_start_yaw_deg;
extern volatile float imu_current_yaw_deg;
extern volatile float imu_turn_tolerance_deg;
extern volatile int32_t imu_turn_speed_counts_per_s;
extern volatile int32_t imu_turn_speed_max_counts_per_s;
extern volatile float imu_straight_target_yaw_deg;
extern volatile float imu_straight_error_deg;
extern volatile int32_t imu_straight_base_speed_counts_per_s;
extern volatile int32_t imu_straight_speed_diff_counts_per_s;
extern volatile int32_t imu_straight_speed_diff_max_counts_per_s;

// 初始化 IMU 姿态闭环参数。
void ImuControlInit(void);
// 指定相对转弯角度并启动原地转弯，单位 deg，正负号决定转弯方向。
bool ImuControlStartTurn(float angle_deg);
// 以当前 yaw 为目标方向启动直线行驶。
bool ImuControlStartStraight(int32_t base_speed_counts_per_s);
// 指定目标 yaw 并启动直线行驶。
bool ImuControlStartStraightWithYaw(float target_yaw_deg, int32_t base_speed_counts_per_s);
// 根据 JY901 最新 yaw 更新当前 IMU 控制模式下的左右电机目标速度。
void ImuControlUpdate(void);
// 停止 IMU 控制并清零两轮目标速度。
void ImuControlStop(void);
// 使能或关闭 IMU 姿态闭环。
void ImuControlSetEnabled(bool enabled);
// 设置原地转弯输出速度限幅，单位 counts/s。
void ImuControlSetTurnSpeedLimit(int32_t speed_counts_per_s);
// 设置原地转弯到达目标的角度误差阈值，单位 deg。
void ImuControlSetTurnTolerance(float tolerance_deg);
// 设置直线 yaw PID 的基础前进速度，单位 counts/s。
void ImuControlSetStraightBaseSpeed(int32_t speed_counts_per_s);
// 设置直线 yaw PID 输出差速限幅，单位 counts/s。
void ImuControlSetStraightSpeedDiffLimit(int32_t speed_diff_counts_per_s);
// 判断原地转弯是否正在执行。
bool ImuControlTurnIsActive(void);
// 判断 yaw 直线控制是否正在执行。
bool ImuControlStraightIsActive(void);
// 判断上一轮原地转弯是否到达目标角度。
bool ImuControlTurnIsReached(void);

#endif /* IMU_CONTROL_H */
