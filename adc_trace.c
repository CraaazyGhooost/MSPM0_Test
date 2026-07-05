/*
 * 模块名称：ADC 循迹采样实现
 * 功能说明：
 * - 实现循迹 ADC 采样模块。
 * - 完成原始采样值保存和电压值换算。
 *
 * 对外接口：
 * - AdcTraceInit()：清零模块内部状态。
 * - AdcTraceSampleTask()：触发一次 ADC 转换并更新结果。
 * - AdcTraceGetRawValue()：返回最近一次原始 ADC 数值。
 * - AdcTraceGetVoltage()：返回最近一次换算后的电压值。
 *
 * 调用流程：
 * 1. 初始化阶段调用 AdcTraceInit()。
 * 2. 周期调度中调用 AdcTraceSampleTask()。
 * 3. 其他模块按需读取采样结果。
 *
 * 注意事项：
 * - 本文件不负责底层 ADC 外设初始化，硬件初始化依赖 SYSCFG_DL_init()。
 * - 如果长期不触发采样，读取到的会一直是上一次的结果。
 */
#include "adc_trace.h"

#include "ti_msp_dl_config.h"

#define ADC_TRACE_TIMEOUT      100000U

static volatile uint16_t adc_trace_raw_value;
static float adc_trace_voltage;

// 初始化循迹传感器采样模块的状态变量。
void AdcTraceInit(void)
{
    // 清零最近一次 ADC 采样结果。
    adc_trace_raw_value = 0U;
    adc_trace_voltage = 0.0f;
}

// 执行一次 ADC 采样并更新原始值和电压值。
void AdcTraceSampleTask(void)
{
    // 触发 ADC 转换并保存换算后的采样结果。
    uint16_t sample;
    uint32_t timeout;

    DL_ADC12_stopConversion(Trace_INST);
    DL_ADC12_enableConversions(Trace_INST);
    DL_ADC12_clearInterruptStatus(Trace_INST,
        DL_ADC12_INTERRUPT_MEM0_RESULT_LOADED);
    DL_ADC12_startConversion(Trace_INST);
    timeout = ADC_TRACE_TIMEOUT;
    while (DL_ADC12_getRawInterruptStatus(Trace_INST,
        DL_ADC12_INTERRUPT_MEM0_RESULT_LOADED) == 0U) {
        if (timeout == 0U) {
            DL_ADC12_stopConversion(Trace_INST);
            adc_trace_raw_value = 0U;
            adc_trace_voltage = 0.0f;
            return;
        }
        timeout--;
    }

    sample = DL_ADC12_getMemResult(Trace_INST, Trace_ADCMEM_0);
    DL_ADC12_stopConversion(Trace_INST);
    adc_trace_raw_value = sample;
    adc_trace_voltage =
        ((float) sample * (float) Trace_ADCMEM_0_REF_VOLTAGE_V) / 4095.0f;
}

// 读取最近一次采样得到的原始 ADC 数值。
uint16_t AdcTraceGetRawValue(void)
{
    // 返回缓存的原始 ADC 数值。
    return adc_trace_raw_value;
}

// 读取最近一次采样换算后的电压值。
float AdcTraceGetVoltage(void)
{
    // 返回缓存的电压换算结果。
    return adc_trace_voltage;
}
