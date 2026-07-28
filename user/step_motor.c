/*
 * 双路步进电机 STEP/DIR 控制。
 * speed_pps > 0: DIR 高电平，按 abs(speed_pps) 输出 STEP 频率。
 * speed_pps < 0: DIR 低电平，按 abs(speed_pps) 输出 STEP 频率。
 * speed_pps = 0: 停止 STEP 输出。
 */
#include "step_motor.h"

#include "control_math.h"
#include "ti_msp_dl_config.h"

#define STEP_MOTOR_MIN_PERIOD_TICKS     (2U)
#define STEP_MOTOR_DUTY_DIVIDER         (2U)

volatile int32_t step_motor_target_speed_pps[STEP_MOTOR_COUNT];
volatile int32_t step_motor_actual_speed_pps[STEP_MOTOR_COUNT];
volatile bool step_motor_enabled[STEP_MOTOR_COUNT];

static uint32_t StepMotorLimitFreq(uint32_t freq_pps, uint32_t clk_hz)
{
    uint32_t max_freq = clk_hz / STEP_MOTOR_MIN_PERIOD_TICKS;

    return (freq_pps > max_freq) ? max_freq : freq_pps;
}

static void StepMotorSetPwm0(uint32_t freq_pps)
{
    uint32_t period_ticks;
    uint32_t duty_ticks;

    if (freq_pps == 0U) {
        DL_TimerG_setCaptureCompareValue(Step1_INST, 0U, GPIO_Step1_C0_IDX);
        DL_TimerG_stopCounter(Step1_INST);
        return;
    }

    period_ticks = Step1_INST_CLK_FREQ / freq_pps;
    duty_ticks = period_ticks / STEP_MOTOR_DUTY_DIVIDER;

    DL_TimerG_setLoadValue(Step1_INST, period_ticks - 1U);
    DL_TimerG_setCaptureCompareValue(Step1_INST, duty_ticks, GPIO_Step1_C0_IDX);
    DL_TimerG_startCounter(Step1_INST);
}

static void StepMotorSetPwm1(uint32_t freq_pps)
{
    uint32_t period_ticks;
    uint32_t duty_ticks;

    if (freq_pps == 0U) {
        DL_TimerG_setCaptureCompareValue(Step2_INST, 0U, GPIO_Step2_C1_IDX);
        DL_TimerG_stopCounter(Step2_INST);
        return;
    }

    period_ticks = Step2_INST_CLK_FREQ / freq_pps;
    duty_ticks = period_ticks / STEP_MOTOR_DUTY_DIVIDER;

    DL_TimerG_setLoadValue(Step2_INST, period_ticks - 1U);
    DL_TimerG_setCaptureCompareValue(Step2_INST, duty_ticks, GPIO_Step2_C1_IDX);
    DL_TimerG_startCounter(Step2_INST);
}

bool StepMotorSetSpeed(uint32_t motor_index, int32_t speed_pps)
{
    uint32_t freq_pps;
    uint32_t clk_hz;

    if (motor_index >= STEP_MOTOR_COUNT) {
        return false;
    }

    clk_hz = (motor_index == 0U) ? Step1_INST_CLK_FREQ : Step2_INST_CLK_FREQ;
    freq_pps = StepMotorLimitFreq(ControlMathAbsInt32ToU32(speed_pps), clk_hz);
    step_motor_target_speed_pps[motor_index] = speed_pps;
    step_motor_enabled[motor_index] = (freq_pps != 0U);
    if (speed_pps > 0) {
        step_motor_actual_speed_pps[motor_index] = (int32_t) freq_pps;
    } else if (speed_pps < 0) {
        step_motor_actual_speed_pps[motor_index] = -(int32_t) freq_pps;
    } else {
        step_motor_actual_speed_pps[motor_index] = 0;
    }

    if (speed_pps > 0) {
        if (motor_index == 0U) {
            DL_GPIO_setPins(Step_Dir_DIR1_PORT, Step_Dir_DIR1_PIN);
        } else {
            DL_GPIO_setPins(Step_Dir_DIR2_PORT, Step_Dir_DIR2_PIN);
        }
    } else if (speed_pps < 0) {
        if (motor_index == 0U) {
            DL_GPIO_clearPins(Step_Dir_DIR1_PORT, Step_Dir_DIR1_PIN);
        } else {
            DL_GPIO_clearPins(Step_Dir_DIR2_PORT, Step_Dir_DIR2_PIN);
        }
    }

    if (motor_index == 0U) {
        StepMotorSetPwm0(freq_pps);
    } else {
        StepMotorSetPwm1(freq_pps);
    }


    return true;
}

bool StepMotorSetSpeeds(int32_t motor0_speed_pps, int32_t motor1_speed_pps)
{
    StepMotorSetSpeed(0U, motor0_speed_pps);
    StepMotorSetSpeed(1U, motor1_speed_pps);

    return true;
}

void StepMotorInit(void)
{
    StepMotorStopAll();
    DL_GPIO_clearPins(Step_Dir_DIR1_PORT, Step_Dir_DIR1_PIN);
    DL_GPIO_clearPins(Step_Dir_DIR2_PORT, Step_Dir_DIR2_PIN);
}

bool StepMotorCanApplySpeeds(int32_t motor0_speed_pps,
    int32_t motor1_speed_pps)
{
    (void) motor0_speed_pps;
    (void) motor1_speed_pps;

    return true;
}

void StepMotorStop(uint32_t motor_index)
{
    if (motor_index < STEP_MOTOR_COUNT) {
        StepMotorSetSpeed(motor_index, 0);
    }
}

void StepMotorStopAll(void)
{
    StepMotorSetSpeed(0U, 0);
    StepMotorSetSpeed(1U, 0);
}

uint32_t StepMotorGetMaxSpeedPpsForMotor(uint32_t motor_index)
{
    if (motor_index == 0U) {
        return Step1_INST_CLK_FREQ / STEP_MOTOR_MIN_PERIOD_TICKS;
    }

    if (motor_index == 1U) {
        return Step2_INST_CLK_FREQ / STEP_MOTOR_MIN_PERIOD_TICKS;
    }

    return 0U;
}

uint32_t StepMotorGetMaxSpeedPps(void)
{
    uint32_t motor0_max;
    uint32_t motor1_max;

    motor0_max = StepMotorGetMaxSpeedPpsForMotor(0U);
    motor1_max = StepMotorGetMaxSpeedPpsForMotor(1U);

    return (motor0_max < motor1_max) ? motor0_max : motor1_max;
}

uint32_t StepMotorGetSharedSpeedPps(void)
{
    return ControlMathAbsInt32ToU32(step_motor_actual_speed_pps[0]);
}
