/*
 * 模块名称：寻迹位置环控制接口
 * 功能说明：
 * - 根据灰度传感器计算出的黑线偏移量运行位置环 PID。
 * - 位置环输出为右电机目标速度减左电机目标速度的差速值。
 * - 差速值叠加到基础前进速度后，写入两个电机速度环目标。
 */
#ifndef TRACE_CONTROL_H
#define TRACE_CONTROL_H

#include <stdbool.h>
#include <stdint.h>

#include "pid.h"

extern volatile PID trace_position_pid;
extern volatile bool trace_control_enabled;
extern volatile int32_t trace_base_speed_counts_per_s;
extern volatile int32_t trace_speed_diff_counts_per_s;

// 初始化寻迹位置环参数和目标速度。
void TraceControlInit(void);
// 根据最新灰度传感器偏移量更新左右电机目标速度。
void TraceControlUpdate(void);
// 设置基础前进速度。
void TraceControlSetBaseSpeed(int32_t speed_counts_per_s);
// 使能或关闭寻迹位置环。
void TraceControlSetEnabled(bool enabled);

#endif /* TRACE_CONTROL_H */
