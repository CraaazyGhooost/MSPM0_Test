#include "ti_msp_dl_config.h"
#include "adc_trace.h"
#include "debug_uart.h"
#include "gray_sensor.h"
#include "motor.h"
#include "trace_control.h"
#include "time_slice.h"
#include "led_blink.h"

TimeSlice slice;
volatile float debug_ch1 = 0.0f;
volatile float debug_ch2 = 0.0f;
volatile float debug_ch3 = 0.0f;
volatile float debug_ch4 = 0.0f;
volatile float debug_ch5 = 0.0f;
volatile float debug_ch6 = 0.0f;
volatile float debug_ch7 = 0.0f;
volatile float debug_ch8 = 0.0f;

#define MOTOR_PID_KP                        (0.25f)
#define MOTOR_PID_KI                        (0.1f)
#define MOTOR_PID_KD                        (0.0f)

int main(void)
{
    LedBlinkMode led_blink_mode = LED_BLINK_ALTERNATE;

    // 初始化系统外设、业务模块和调试通道。
    SYSCFG_DL_init();
    AdcTraceInit();
    GraySensorInit();
    DebugUartInit();
    MotorInit();

    motor_speed_pid[0].kp = MOTOR_PID_KP;
    motor_speed_pid[0].ki = MOTOR_PID_KI;
    motor_speed_pid[0].kd = MOTOR_PID_KD;

    motor_speed_pid[1].kp = MOTOR_PID_KP;
    motor_speed_pid[1].ki = MOTOR_PID_KI;
    motor_speed_pid[1].kd = MOTOR_PID_KD;

    TraceControlInit();

    DebugUartSetChannel(0, &debug_ch1);
    DebugUartSetChannel(1, &debug_ch2);
    DebugUartSetChannelCount(2);

    NVIC_EnableIRQ(TIM_Slice_INST_INT_IRQN);

    LedBlinkSetMode(led_blink_mode);

    while (1) {
        DebugUartProcessCommands();

        if (gray_sensor_sample_pending) {
            gray_sensor_sample_pending = false;
            GraySensorSampleTask();
            TraceControlUpdate();

            if (!GraySensorLineDetected()) {
                if (led_blink_mode != LED_BLINK_LED3_FLASH) {
                    led_blink_mode = LED_BLINK_LED3_FLASH;
                    LedBlinkSetMode(led_blink_mode);
                }
            } else if (led_blink_mode != LED_BLINK_ALTERNATE) {
                led_blink_mode = LED_BLINK_ALTERNATE;
                LedBlinkSetMode(led_blink_mode);
            }
        }

        debug_ch1 = (float) GraySensorGetLineOffset();
        debug_ch2 = GraySensorLineDetected() ? 1.0f : 0.0f;

        __WFI();
    }
}
