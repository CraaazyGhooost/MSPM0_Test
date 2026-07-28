/*
 * 模块名称：电机速度环控制实现
 * 功能说明：
 * - 实现双路电机的编码器测速、双 PWM 输出和速度环 PID 闭环。
 * - 调试和控制状态直接通过 motor_* 全局变量读写，不再额外封装反馈结构体。
 */
#include "motor.h"

#include "ti_msp_dl_config.h"

#define MOTOR_SPEED_PERIOD_MS   50U
#define MOTOR_PWM_PERIOD        1000U
#define MOTOR_PWM_MAX           ((float) MOTOR_PWM_PERIOD)
#define MOTOR_PID_KP            0.25f
#define MOTOR_PID_KI            0.1f
#define MOTOR_PID_KD            0.0f
#define MOTOR_PID_MAX_INT       10000.0f
#define MOTOR_STOP_DEADBAND     1.0f
#define MOTOR_WHEEL_DIAMETER_M  0.06f
#define MOTOR_REDUCTION_RATIO   28.0f
#define MOTOR_ENCODER_PPR       13.0f
#define MOTOR_PI                3.14159f

volatile int32_t motor_position_count[2];
volatile int32_t motor_speed_counts_per_s[2];
volatile float motor_line_speed_mps[2];
volatile int32_t motor_target_speed_counts_per_s[2];
volatile int32_t motor_pwm_output[2];
volatile bool motor_closed_loop_enabled[2];
volatile PID motor_speed_pid[2];

static const uint32_t motor_pin_a[2] = {
    Encoder_M1A_PIN,
    Encoder_M2A_PIN
};
static const uint32_t motor_pin_b[2] = {
    Encoder_M1B_PIN,
    Encoder_M2B_PIN
};
static const uint32_t motor_pwm_forward_index[2] = {
    GPIO_Motor_C0_IDX,
    GPIO_Motor_C2_IDX
};
static const uint32_t motor_pwm_reverse_index[2] = {
    GPIO_Motor_C1_IDX,
    GPIO_Motor_C3_IDX
};

static uint8_t motor_state[2];
static int32_t motor_last_sample_count[2];
static uint32_t motor_tick_ms;

static float MotorCountsPerSecondToLineSpeed(int32_t speed_counts_per_s)
{
    return MOTOR_PI * MOTOR_WHEEL_DIAMETER_M * (float) speed_counts_per_s /
        MOTOR_REDUCTION_RATIO / MOTOR_ENCODER_PPR;
}

// 根据控制量设置 H 桥两路 PWM 占空比。
static void MotorApplyOutput(uint32_t motor_index, float control)
{
    // 将带符号控制量转换为正反转 PWM 占空比。
    uint32_t duty;
    uint32_t forward_duty = 0U;
    uint32_t reverse_duty = 0U;

    if ((control > -MOTOR_STOP_DEADBAND) && (control < MOTOR_STOP_DEADBAND)) {
        control = 0.0f;
    }

    if (control >= 0.0f) {
        forward_duty = (uint32_t) control;
    } else {
        reverse_duty = (uint32_t) (-control);
    }

    if (forward_duty > MOTOR_PWM_PERIOD) {
        forward_duty = MOTOR_PWM_PERIOD;
    }
    if (reverse_duty > MOTOR_PWM_PERIOD) {
        reverse_duty = MOTOR_PWM_PERIOD;
    }

    duty = (forward_duty > 0U) ? forward_duty : reverse_duty;
    motor_pwm_output[motor_index] = (forward_duty > 0U) ? (int32_t) duty : -(int32_t) duty;
    DL_TimerA_setCaptureCompareValue(Motor_INST,
        reverse_duty, motor_pwm_forward_index[motor_index]);
    DL_TimerA_setCaptureCompareValue(Motor_INST,
        forward_duty, motor_pwm_reverse_index[motor_index]);
}

// 执行一次电机速度环 PID 计算并刷新输出。
static void MotorRunSpeedLoop(uint32_t motor_index)
{
    // 运行指定电机的速度闭环并刷新 PWM 输出。
    volatile PID* pid = &motor_speed_pid[motor_index];

    PIDSetTarget(pid, (float) motor_target_speed_counts_per_s[motor_index]);
    PIDSetActual(pid, (float) motor_speed_counts_per_s[motor_index]);
    MotorApplyOutput(motor_index, PIDCalculate(pid));
}

// 读取编码器 AB 相当前组合状态。
static uint8_t MotorReadState(uint32_t pin_a, uint32_t pin_b)
{
    // 读取 AB 相输入并组合成两位状态值。
    uint8_t state = 0U;
    uint32_t pins = DL_GPIO_readPins(GPIOB, pin_a | pin_b);

    if ((pins & pin_a) != 0U) {
        state |= 0x01U;
    }
    if ((pins & pin_b) != 0U) {
        state |= 0x02U;
    }

    return state;
}

// 根据编码器状态跳变更新电机位置计数。
static void MotorUpdateDecoder(uint32_t motor_index)
{
    // 根据上一次和当前 AB 相状态累加编码器计数。
    static const int8_t transition_table[16] = {
        0, -1, 1, 0,
        1, 0, 0, -1,
        -1, 0, 0, 1,
        0, 1, -1, 0
    };
    uint8_t next_state;
    uint8_t transition;

    next_state = MotorReadState(motor_pin_a[motor_index], motor_pin_b[motor_index]);
    transition = (uint8_t) ((motor_state[motor_index] << 2) | next_state);
    motor_position_count[motor_index] += transition_table[transition];
    motor_state[motor_index] = next_state;
}

// 初始化电机测速和速度环控制模块。
void MotorInit(void)
{
    // 初始化电机状态、PID 参数和编码器中断。
    motor_tick_ms = 0U;

    motor_state[0] = MotorReadState(motor_pin_a[0], motor_pin_b[0]);
    motor_position_count[0] = 0;
    motor_last_sample_count[0] = 0;
    motor_speed_counts_per_s[0] = 0;
    motor_line_speed_mps[0] = 0.0f;
    motor_target_speed_counts_per_s[0] = 0;
    motor_pwm_output[0] = 0;
    motor_closed_loop_enabled[0] = false;
    PIDInit(&motor_speed_pid[0], MOTOR_PID_KP, MOTOR_PID_KI, MOTOR_PID_KD,
        MOTOR_PID_MAX_INT, MOTOR_PWM_MAX);
    MotorApplyOutput(0U, 0.0f);

    motor_state[1] = MotorReadState(motor_pin_a[1], motor_pin_b[1]);
    motor_position_count[1] = 0;
    motor_last_sample_count[1] = 0;
    motor_speed_counts_per_s[1] = 0;
    motor_line_speed_mps[1] = 0.0f;
    motor_target_speed_counts_per_s[1] = 0;
    motor_pwm_output[1] = 0;
    motor_closed_loop_enabled[1] = false;
    PIDInit(&motor_speed_pid[1], MOTOR_PID_KP, MOTOR_PID_KI, MOTOR_PID_KD,
        MOTOR_PID_MAX_INT, MOTOR_PWM_MAX);
    MotorApplyOutput(1U, 0.0f);

    NVIC_EnableIRQ(GPIOB_INT_IRQn);
}

// 每 1ms 更新一次电机测速和速度环输出。
void MotorTick1ms(void)
{
    // 累计 1ms 节拍，到测速周期后更新速度环。
    int32_t delta;

    motor_tick_ms++;
    if (motor_tick_ms < MOTOR_SPEED_PERIOD_MS) {
        return;
    }

    motor_tick_ms = 0U;

    delta = motor_position_count[0] - motor_last_sample_count[0];
    motor_last_sample_count[0] = motor_position_count[0];
    motor_speed_counts_per_s[0] =
        (delta * 1000) / (int32_t) MOTOR_SPEED_PERIOD_MS;
    motor_line_speed_mps[0] =
        MotorCountsPerSecondToLineSpeed(motor_speed_counts_per_s[0]);

    if (motor_closed_loop_enabled[0]) {
        MotorRunSpeedLoop(0U);
    } else {
        PIDReset(&motor_speed_pid[0]);
        MotorApplyOutput(0U, 0.0f);
    }

    delta = motor_position_count[1] - motor_last_sample_count[1];
    motor_last_sample_count[1] = motor_position_count[1];
    motor_speed_counts_per_s[1] =
        (delta * 1000) / (int32_t) MOTOR_SPEED_PERIOD_MS;
    motor_line_speed_mps[1] =
        MotorCountsPerSecondToLineSpeed(motor_speed_counts_per_s[1]);

    if (motor_closed_loop_enabled[1]) {
        MotorRunSpeedLoop(1U);
    } else {
        PIDReset(&motor_speed_pid[1]);
        MotorApplyOutput(1U, 0.0f);
    }
}

// 让所有电机立即停止输出。
void MotorStopAll(void)
{
    // 关闭闭环并清零所有电机输出。
    motor_target_speed_counts_per_s[0] = 0;
    motor_closed_loop_enabled[0] = false;
    PIDReset(&motor_speed_pid[0]);
    motor_speed_pid[0].target = 0.0f;
    motor_speed_pid[0].actual = (float) motor_speed_counts_per_s[0];
    MotorApplyOutput(0U, 0.0f);

    motor_target_speed_counts_per_s[1] = 0;
    motor_closed_loop_enabled[1] = false;
    PIDReset(&motor_speed_pid[1]);
    motor_speed_pid[1].target = 0.0f;
    motor_speed_pid[1].actual = (float) motor_speed_counts_per_s[1];
    MotorApplyOutput(1U, 0.0f);
}

// 处理编码器引脚中断并更新两个电机的计数。
void GROUP1_IRQHandler(void)
{
    // 读取 GPIO 中断状态并分别更新两个编码器。
    uint32_t status;

    status = DL_GPIO_getEnabledInterruptStatus(GPIOB,
        Encoder_M1A_PIN |
        Encoder_M1B_PIN |
        Encoder_M2A_PIN |
        Encoder_M2B_PIN);

    if ((status & (Encoder_M1A_PIN | Encoder_M1B_PIN)) != 0U) {
        MotorUpdateDecoder(0U);
        DL_GPIO_clearInterruptStatus(GPIOB,
            status & (Encoder_M1A_PIN | Encoder_M1B_PIN));
    }

    if ((status & (Encoder_M2A_PIN | Encoder_M2B_PIN)) != 0U) {
        MotorUpdateDecoder(1U);
        DL_GPIO_clearInterruptStatus(GPIOB,
            status & (Encoder_M2A_PIN | Encoder_M2B_PIN));
    }
}
