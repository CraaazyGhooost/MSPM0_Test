/*
 * 模块名称：ADC 循迹采样接口
 * 功能说明：
 * - 声明循迹 ADC 采样模块的对外接口。
 * - 提供初始化、执行一次采样、读取原始值、读取电压值等能力。
 *
 * 对外接口：
 * - AdcTraceInit()：初始化模块状态。
 * - AdcTraceSampleTask()：执行一次 ADC 采样。
 * - AdcTraceGetRawValue()：读取最近一次原始采样值。
 * - AdcTraceGetVoltage()：读取最近一次换算后的电压值。
 *
 * 调用流程：
 * 1. 系统完成 SYSCFG_DL_init() 后调用 AdcTraceInit()。
 * 2. 在周期任务中调用 AdcTraceSampleTask()。
 * 3. 在业务代码中读取采样结果。
 *
 * 注意事项：
 * - 本模块依赖 SysConfig 已经完成 ADC 外设初始化。
 * - 采样结果只保存最近一次，不做历史缓存。
 */
#ifndef ADC_TRACE_H
#define ADC_TRACE_H

#include <stdint.h>

// 初始化循迹传感器采样模块的状态变量。
void AdcTraceInit(void);
// 执行一次 ADC 采样并更新原始值和电压值。
void AdcTraceSampleTask(void);
// 读取最近一次采样得到的原始 ADC 数值。
uint16_t AdcTraceGetRawValue(void);
// 读取最近一次采样换算后的电压值。
float AdcTraceGetVoltage(void);

#endif /* ADC_TRACE_H */
