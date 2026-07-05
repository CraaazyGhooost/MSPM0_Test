/*
 * 模块名称：灰度传感器采样实现
 * 功能说明：
 * - 实现 8 路灰度传感器的选路和 ADC 采样。
 * - 每路采样 8 次后取平均值，保存最近一次采样结果。
 *
 * 对外接口：
 * - GraySensorInit()：清零模块内部状态。
 * - GraySensorSampleTask()：采集并更新 8 路灰度传感器原始值。
 * - GraySensorGetRawValue()：返回指定通道最近一次原始 ADC 数值。
 * - GraySensorGetRawValues()：拷贝 8 路最近一次原始 ADC 数值。
 *
 * 调用流程：
 * 1. 初始化阶段调用 GraySensorInit()。
 * 2. 周期调度中调用 GraySensorSampleTask()。
 * 3. 其他模块按需读取采样结果。
 *
 * 注意事项：
 * - 地址线沿用 CCS_ADC_Interrupt 工程的取反选路逻辑。
 * - ADC 使用 SysConfig 中的 Trace 实例、PA27 输入和 Trace_ADCMEM_0。
 */
#include "gray_sensor.h"

#include "ti_msp_dl_config.h"

#define GRAY_SENSOR_SAMPLE_COUNT    8U
#define GRAY_SENSOR_ADC_TIMEOUT     100000U
#define GRAY_SENSOR_ADC_SAMPLE_CYCLES  8U

volatile bool gray_sensor_sample_pending;
static volatile uint16_t gray_sensor_raw_value[GRAY_SENSOR_COUNT];

// 运行时固定 Trace ADC 采样参数，避免 SysConfig GUI 保存时丢失关键配置。
static void GraySensorConfigureAdc(void)
{
    static const DL_ADC12_ClockConfig gray_sensor_adc_clock_config = {
        .clockSel = DL_ADC12_CLOCK_SYSOSC,
        .divideRatio = DL_ADC12_CLOCK_DIVIDE_8,
        .freqRange = DL_ADC12_CLOCK_FREQ_RANGE_24_TO_32,
    };

    DL_ADC12_stopConversion(Trace_INST);
    DL_ADC12_disableConversions(Trace_INST);
    DL_ADC12_setClockConfig(Trace_INST,
        (DL_ADC12_ClockConfig*) &gray_sensor_adc_clock_config);
    DL_ADC12_setSampleTime0(Trace_INST, GRAY_SENSOR_ADC_SAMPLE_CYCLES);
    DL_ADC12_clearInterruptStatus(Trace_INST,
        DL_ADC12_INTERRUPT_MEM0_RESULT_LOADED);
    DL_ADC12_enableInterrupt(Trace_INST,
        DL_ADC12_INTERRUPT_MEM0_RESULT_LOADED);
    DL_ADC12_enableConversions(Trace_INST);
}

// 设置灰度传感器选路地址。
static void GraySensorSetAddress(uint32_t channel)
{
    // 地址线为取反逻辑，和 CCS_ADC_Interrupt 工程保持一致。
    if ((channel & 0x01U) == 0U) {
        DL_GPIO_setPins(ADC_Choose_PORT, ADC_Choose_ADC0_PIN);
    } else {
        DL_GPIO_clearPins(ADC_Choose_PORT, ADC_Choose_ADC0_PIN);
    }

    if ((channel & 0x02U) == 0U) {
        DL_GPIO_setPins(ADC_Choose_PORT, ADC_Choose_ADC1_PIN);
    } else {
        DL_GPIO_clearPins(ADC_Choose_PORT, ADC_Choose_ADC1_PIN);
    }

    if ((channel & 0x04U) == 0U) {
        DL_GPIO_setPins(ADC_Choose_PORT, ADC_Choose_ADC2_PIN);
    } else {
        DL_GPIO_clearPins(ADC_Choose_PORT, ADC_Choose_ADC2_PIN);
    }
}

// 等待选路后的模拟量稳定。
static void GraySensorDelayUs(uint32_t us)
{
    // 使用 SysConfig 生成的 CPUCLK_FREQ 做短延时，只用于选路后等待响应。
    volatile uint32_t count = us * (CPUCLK_FREQ / 1000000U);

    while (count-- != 0U) {
    }
}

// 读取一次灰度传感器 ADC 原始值。
static uint16_t GraySensorReadAdc(void)
{
    // 触发一次 ADC 转换并读取 SysConfig 选定的 ADC memory。
    uint16_t result;
    uint32_t timeout;

    DL_ADC12_stopConversion(Trace_INST);
    DL_ADC12_enableConversions(Trace_INST);
    DL_ADC12_clearInterruptStatus(Trace_INST,
        DL_ADC12_INTERRUPT_MEM0_RESULT_LOADED);
    DL_ADC12_startConversion(Trace_INST);
    timeout = GRAY_SENSOR_ADC_TIMEOUT;
    while (DL_ADC12_getRawInterruptStatus(Trace_INST,
        DL_ADC12_INTERRUPT_MEM0_RESULT_LOADED) == 0U) {
        if (timeout == 0U) {
            DL_ADC12_stopConversion(Trace_INST);
            return 0U;
        }
        timeout--;
    }

    result = DL_ADC12_getMemResult(Trace_INST, Trace_ADCMEM_0);
    DL_ADC12_stopConversion(Trace_INST);

    return result;
}

// 初始化灰度传感器采样模块的状态变量。
void GraySensorInit(void)
{
    // 清零 8 路最近一次 ADC 采样结果。
    uint32_t i;

    GraySensorConfigureAdc();

    for (i = 0U; i < GRAY_SENSOR_COUNT; i++) {
        gray_sensor_raw_value[i] = 0U;
    }
    gray_sensor_sample_pending = false;
}

// 采集 8 路灰度传感器模拟值。
void GraySensorSampleTask(void)
{
    // 依次切换 8 路地址，每路采样 8 次后取平均值。
    uint32_t channel;
    uint32_t sample_index;
    uint32_t sum;

    for (channel = 0U; channel < GRAY_SENSOR_COUNT; channel++) {
        GraySensorSetAddress(channel);
        GraySensorDelayUs(1U);

        sum = 0U;
        for (sample_index = 0U; sample_index < GRAY_SENSOR_SAMPLE_COUNT;
            sample_index++) {
            sum += GraySensorReadAdc();
        }

        gray_sensor_raw_value[GRAY_SENSOR_COUNT - 1U - channel] =
            (uint16_t) (sum / GRAY_SENSOR_SAMPLE_COUNT);
    }
}

// 读取指定通道最近一次原始 ADC 数值。
uint16_t GraySensorGetRawValue(uint32_t channel)
{
    // 超出范围时返回 0，避免访问数组越界。
    if (channel >= GRAY_SENSOR_COUNT) {
        return 0U;
    }

    return gray_sensor_raw_value[channel];
}

// 拷贝 8 路最近一次原始 ADC 数值。
void GraySensorGetRawValues(uint16_t* result)
{
    // result 由调用者保证有效，按通道顺序拷贝最近一次结果。
    uint32_t i;

    for (i = 0U; i < GRAY_SENSOR_COUNT; i++) {
        result[i] = gray_sensor_raw_value[i];
    }
}
