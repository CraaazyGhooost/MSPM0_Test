/*
 * 模块名称：灰度传感器采样接口
 * 功能说明：
 * - 声明 8 路灰度传感器采样模块的对外接口。
 * - 通过 SysConfig 中的 ADC 和选路 GPIO 读取传感器模拟值。
 *
 * 对外接口：
 * - GraySensorInit()：初始化模块状态。
 * - GraySensorSampleTask()：采集 8 路灰度传感器模拟值。
 * - GraySensorGetRawValue()：读取指定通道最近一次原始值。
 * - GraySensorGetRawValues()：拷贝 8 路最近一次原始值。
 * - GraySensorGetLineOffset()：读取黑线相对中心偏移量。
 * - GraySensorLineDetected()：判断当前是否检测到有效黑线。
 * - GraySensorGetLineContrast()：读取本次 8 路 ADC 的最大最小差值。
 *
 * 调用流程：
 * 1. 系统完成 SYSCFG_DL_init() 后调用 GraySensorInit()。
 * 2. 在周期任务中调用 GraySensorSampleTask()。
 * 3. 在业务代码中读取灰度传感器结果。
 *
 * 注意事项：
 * - 本模块依赖 SysConfig 已经完成 Trace ADC 和 ADC_Choose GPIO 初始化。
 * - GraySensorInit() 会在运行时校正 Trace ADC 的采样分频、采样时间和 MEM0 标志配置。
 * - 选路 GPIO 和 ADC memory 名称来自 SysConfig，不在代码里硬编码端口引脚。
 */
#ifndef GRAY_SENSOR_H
#define GRAY_SENSOR_H

#include <stdint.h>
#include <stdbool.h>

#define GRAY_SENSOR_COUNT       8U

extern volatile bool gray_sensor_sample_pending;

// 初始化灰度传感器采样模块的状态变量。
void GraySensorInit(void);
// 采集 8 路灰度传感器模拟值。
void GraySensorSampleTask(void);
// 读取指定通道最近一次原始 ADC 数值。
uint16_t GraySensorGetRawValue(uint32_t channel);
// 拷贝 8 路最近一次原始 ADC 数值。
void GraySensorGetRawValues(uint16_t* result);
// 读取黑线相对中心的偏移量，负值为左偏，正值为右偏。
int32_t GraySensorGetLineOffset(void);
// 判断当前采样是否检测到有效黑线。
bool GraySensorLineDetected(void);
// 读取 8 路原始 ADC 的最大最小差值，用于观察黑白对比度。
uint16_t GraySensorGetLineContrast(void);

#endif /* GRAY_SENSOR_H */
