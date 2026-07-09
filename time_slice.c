/*
 * 模块名称：软件时间片调度实现
 * 功能说明：
 * - 实现基于 1ms 定时中断的软件时间片调度。
 * - 负责分发电机控制、ADC 采样、调试串口发送和状态指示等周期任务。
 *
 * 对外接口：
 * - TIM_Slice_INST_IRQHandler()：1ms 定时器中断入口。
 * - TimeSliceCheck()：执行不同时间片上的周期任务。
 *
 * 当前周期任务示例：
 * - 每 1ms 更新电机测速和速度环
 * - 每 10ms 采样一次灰度传感器
 * - 每 100ms 发送一次调试串口数据
 * - 每 500ms 翻转一次测试 LED
 *
 * 注意事项：
 * - 这里适合放短小且固定周期的任务，不适合塞入耗时很长的业务逻辑。
 * - 扩展任务时建议继续保持每个时间片职责清晰。
 */
#include "time_slice.h"

#include "debug_uart.h"
#include "gray_sensor.h"
#include "jy901.h"
#include "led_blink.h"
#include "motor.h"
#include "step_motor.h"
#include "ti_msp_dl_config.h"

extern TimeSlice slice;

// 处理 1ms 定时器中断并触发时间片任务。
void TIM_Slice_INST_IRQHandler(void)
{
    // 判断定时器中断来源，只处理 1ms 装载事件。
    uint32_t pending;

    pending = DL_TimerA_getPendingInterrupt(TIM_Slice_INST);
    if (pending != DL_TIMERA_IIDX_LOAD) {
        return;
    }

    DL_TimerA_clearInterruptStatus(TIM_Slice_INST,
        DL_TIMERA_INTERRUPT_LOAD_EVENT);

    TimeSliceCheck(&slice);
}

// 按不同时间片执行各个周期任务。
void TimeSliceCheck(TimeSlice* time_slice){
    // 按固定周期分发各个短任务。
    MotorTick1ms();

    if(++time_slice->cnt_10ms >= 10){
        time_slice->cnt_10ms = 0;

        gray_sensor_sample_pending = true;
    }
    if(++time_slice->cnt_50ms >= 50){
        time_slice->cnt_50ms = 0;

        jy901_sample_pending = true;
    }
    if(++time_slice->cnt_100ms >= 100){
        time_slice->cnt_100ms = 0;

        DebugUartSend();

        DL_GPIO_togglePins(Test_PORT, Test_LED_PIN);
    }
    if(++time_slice->cnt_200ms >= 200){
        time_slice->cnt_200ms = 0;

        LedBlinkTask();
    }
    if(++time_slice->cnt_500ms >= 500){
        time_slice->cnt_500ms = 0;
    }
    if(++time_slice->cnt_1s >= 1000){
        time_slice->cnt_1s = 0;
    }
    if(++time_slice->cnt_2s >= 2000){
        time_slice->cnt_2s = 0;
    }
    if(++time_slice->cnt_5s >= 5000){
        time_slice->cnt_5s = 0;
    }
}
