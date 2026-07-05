#include "ti_msp_dl_config.h"
#include "adc_trace.h"
#include "debug_uart.h"
#include "gray_sensor.h"
#include "motor.h"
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

#define MOTOR_TARGET_SPEED_COUNTS_PER_S     (2000)
#define MOTOR_PID_KP                        (0.25f)
#define MOTOR_PID_KI                        (0.1f)
#define MOTOR_PID_KD                        (0.0f)

int main(void)
{
    // 初始化系统外设、业务模块和调试通道。
    SYSCFG_DL_init();
    AdcTraceInit();
    GraySensorInit();
    DebugUartInit();
    MotorInit();

    motor_speed_pid[0].kp = MOTOR_PID_KP;
    motor_speed_pid[0].ki = MOTOR_PID_KI;
    motor_speed_pid[0].kd = MOTOR_PID_KD;
    motor_target_speed_counts_per_s[0] = MOTOR_TARGET_SPEED_COUNTS_PER_S;
    motor_closed_loop_enabled[0] = true;

    motor_speed_pid[1].kp = MOTOR_PID_KP;
    motor_speed_pid[1].ki = MOTOR_PID_KI;
    motor_speed_pid[1].kd = MOTOR_PID_KD;
    motor_target_speed_counts_per_s[1] = MOTOR_TARGET_SPEED_COUNTS_PER_S;
    motor_closed_loop_enabled[1] = true;

    DebugUartSetChannel(0, &debug_ch1);
    DebugUartSetChannel(1, &debug_ch2);
    DebugUartSetChannel(2, &debug_ch3);
    DebugUartSetChannelCount(3);

    // DebugUartSetChannel(0, &debug_ch1);
    // DebugUartSetChannel(1, &debug_ch2);
    // DebugUartSetChannel(2, &debug_ch3);
    // DebugUartSetChannel(3, &debug_ch4);
    // DebugUartSetChannel(4, &debug_ch5);
    // DebugUartSetChannel(5, &debug_ch6);
    // DebugUartSetChannel(6, &debug_ch7);
    // DebugUartSetChannel(7, &debug_ch8);
    // DebugUartSetChannelCount(8);

    NVIC_EnableIRQ(TIM_Slice_INST_INT_IRQN);

    LedBlinkSetMode(LED_BLINK_LEFT_RIGHT);

    while (1) {
        DebugUartProcessCommands();

        if (gray_sensor_sample_pending) {
            gray_sensor_sample_pending = false;
            GraySensorSampleTask();
        }

        debug_ch1 = (float) GraySensorGetLineOffset();
        debug_ch2 = GraySensorLineDetected() ? 1.0f : 0.0f;
        debug_ch3 = (float) GraySensorGetLineContrast();

        // debug_ch1 = (float) motor_target_speed_counts_per_s[0];
        // debug_ch2 = (float) motor_speed_counts_per_s[0];
        // debug_ch3 = (float) motor_target_speed_counts_per_s[1];
        // debug_ch4 = (float) motor_speed_counts_per_s[1];

        // debug_ch1 = (float) GraySensorGetRawValue(0U);
        // debug_ch2 = (float) GraySensorGetRawValue(1U);
        // debug_ch3 = (float) GraySensorGetRawValue(2U);
        // debug_ch4 = (float) GraySensorGetRawValue(3U);
        // debug_ch5 = (float) GraySensorGetRawValue(4U);
        // debug_ch6 = (float) GraySensorGetRawValue(5U);
        // debug_ch7 = (float) GraySensorGetRawValue(6U);
        // debug_ch8 = (float) GraySensorGetRawValue(7U);

        __WFI();
    }
}
