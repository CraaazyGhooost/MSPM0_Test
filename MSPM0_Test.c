#include "ti_msp_dl_config.h"
#include "adc_trace.h"
#include "debug_uart.h"
#include "gray_sensor.h"
#include "jy901.h"
#include "motor.h"
#include "step_motor.h"
#include "trace_control.h"
#include "imu_control.h"
#include "time_slice.h"
#include "led_blink.h"
#include "zdt_stepper_uart.h"

TimeSlice slice;
volatile float debug_ch1 = 0.0f;
volatile float debug_ch2 = 0.0f;
volatile float debug_ch3 = 0.0f;

int main(void)
{
    LedBlinkMode led_blink_mode = LED_BLINK_ALTERNATE;
    Jy901Data jy901_data;

    // 初始化系统外设、业务模块和调试通道。
    SYSCFG_DL_init();
    AdcTraceInit();
    GraySensorInit();
    DebugUartInit();
    Jy901Init();
    ZdtStepperUartInit();
    MotorInit();
    StepMotorInit();

    TraceControlInit();
    ImuControlInit();

    DebugUartSetChannel(0, &debug_ch1);
    DebugUartSetChannel(1, &debug_ch2);
    DebugUartSetChannel(2, &debug_ch3);
    DebugUartSetChannelCount(3);

    NVIC_EnableIRQ(TIM_Slice_INST_INT_IRQN);

    LedBlinkSetMode(led_blink_mode);

    while (1) {
        DebugUartProcessCommands();

        if (gray_sensor_sample_pending) {
            gray_sensor_sample_pending = false;
            GraySensorSampleTask();
            TraceControlUpdate();

            if (!GraySensorLineDetected()) {
                if (led_blink_mode != LED_BLINK_LED1_FLASH) {
                    led_blink_mode = LED_BLINK_LED1_FLASH;
                    LedBlinkSetMode(led_blink_mode);
                }
            } else if (led_blink_mode != LED_BLINK_ALTERNATE) {
                led_blink_mode = LED_BLINK_ALTERNATE;
                LedBlinkSetMode(led_blink_mode);
            }
        }

        if (jy901_sample_pending) {
            jy901_sample_pending = false;
            if (Jy901ReadData(&jy901_data)) {
                debug_ch1 = jy901_data.roll_deg;
                debug_ch2 = jy901_data.pitch_deg;
                debug_ch3 = jy901_data.yaw_deg;
                ImuControlUpdate();
            }
        }

        __WFI();
    }
}
