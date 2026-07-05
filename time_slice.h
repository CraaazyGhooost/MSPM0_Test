/*
 * 模块名称：软件时间片调度接口
 * 功能说明：
 * - 声明软件时间片调度模块的数据结构和接口。
 * - 用于把 1ms 周期扩展成多个更长的软件任务周期。
 *
 * 对外接口：
 * - TimeSliceCheck()：根据当前计数执行各个时间片任务。
 *
 * 调用流程：
 * 1. 全局定义一个 TimeSlice 结构体变量。
 * 2. 在 1ms 定时器中断中调用 TimeSliceCheck()。
 * 3. 在内部根据不同计数安排任务。
 *
 * 注意事项：
 * - 本模块本身不创建定时器，只负责软件分时调度。
 */
#ifndef TIME_SLICE_H
#define TIME_SLICE_H

#include <stdbool.h>
#include <stdint.h>


typedef struct{
    uint32_t cnt_10ms;
    uint32_t cnt_50ms;
    uint32_t cnt_100ms;
    uint32_t cnt_200ms;
    uint32_t cnt_500ms;
    uint32_t cnt_1s;
    uint32_t cnt_2s;
    uint32_t cnt_5s;
}TimeSlice;

// 按不同时间片执行各个周期任务。
void TimeSliceCheck(TimeSlice* time_slice);

#endif /* TIME_SLICE_H */
