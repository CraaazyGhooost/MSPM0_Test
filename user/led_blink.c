/*
 * 模块名称：指示灯闪烁实现
 * 功能说明：
 * - 实现 LEDs_PORT 对应指示灯的序列闪烁。
 * - 通过简单的步骤数组描述不同闪烁方式。
 *
 * 对外接口：
 * - LedBlinkSetMode()：切换到预设闪烁模式。
 * - LedBlinkSetSequence()：切换到自定义闪烁序列。
 * - LedBlinkTask()：按当前序列刷新一次 LED 状态。
 *
 * 注意事项：
 * - 本模块只负责刷新 GPIO 输出，调用周期由外部调度决定。
 */
#include "led_blink.h"

#include <stddef.h>

#include "ti_msp_dl_config.h"

#define LEDS_ALL_PINS       (LEDs_Led1_PIN | LEDs_Led2_PIN | LEDs_Led3_PIN)

static const uint32_t led_blink_alternate_steps[] = {
    LEDs_Led1_PIN,
    LEDs_Led2_PIN,
    LEDs_Led3_PIN
};

static const uint32_t led_blink_all_flash_steps[] = {
    LEDS_ALL_PINS,
    0
};

static const uint32_t led_blink_left_right_steps[] = {
    LEDs_Led1_PIN,
    LEDs_Led2_PIN,
    LEDs_Led3_PIN,
    LEDs_Led2_PIN
};

static const uint32_t led_blink_all_on_steps[] = {
    LEDS_ALL_PINS
};

static const uint32_t led_blink_all_off_steps[] = {
    0
};

static const uint32_t led_blink_led1_flash_steps[] = {
    LEDs_Led1_PIN,
    0
};

static const uint32_t led_blink_led2_flash_steps[] = {
    LEDs_Led2_PIN,
    0
};

static const uint32_t led_blink_led3_flash_steps[] = {
    LEDs_Led3_PIN,
    0
};

static const uint32_t led_blink_pair_alternate_steps[] = {
    LEDs_Led1_PIN | LEDs_Led3_PIN,
    LEDs_Led2_PIN
};

static const uint32_t led_blink_fill_up_steps[] = {
    LEDs_Led1_PIN,
    LEDs_Led1_PIN | LEDs_Led2_PIN,
    LEDS_ALL_PINS,
    0
};

static const uint32_t led_blink_drain_down_steps[] = {
    LEDS_ALL_PINS,
    LEDs_Led1_PIN | LEDs_Led2_PIN,
    LEDs_Led1_PIN,
    0
};

static const uint32_t led_blink_heartbeat_steps[] = {
    LEDS_ALL_PINS,
    0,
    LEDS_ALL_PINS,
    0,
    0
};

static const LedBlinkSequence led_blink_sequences[LED_BLINK_MODE_COUNT] = {
    [LED_BLINK_ALTERNATE] = {
        led_blink_alternate_steps,
        sizeof(led_blink_alternate_steps) / sizeof(led_blink_alternate_steps[0])
    },
    [LED_BLINK_ALL_FLASH] = {
        led_blink_all_flash_steps,
        sizeof(led_blink_all_flash_steps) / sizeof(led_blink_all_flash_steps[0])
    },
    [LED_BLINK_LEFT_RIGHT] = {
        led_blink_left_right_steps,
        sizeof(led_blink_left_right_steps) / sizeof(led_blink_left_right_steps[0])
    },
    [LED_BLINK_ALL_ON] = {
        led_blink_all_on_steps,
        sizeof(led_blink_all_on_steps) / sizeof(led_blink_all_on_steps[0])
    },
    [LED_BLINK_ALL_OFF] = {
        led_blink_all_off_steps,
        sizeof(led_blink_all_off_steps) / sizeof(led_blink_all_off_steps[0])
    },
    [LED_BLINK_LED1_FLASH] = {
        led_blink_led1_flash_steps,
        sizeof(led_blink_led1_flash_steps) / sizeof(led_blink_led1_flash_steps[0])
    },
    [LED_BLINK_LED2_FLASH] = {
        led_blink_led2_flash_steps,
        sizeof(led_blink_led2_flash_steps) / sizeof(led_blink_led2_flash_steps[0])
    },
    [LED_BLINK_LED3_FLASH] = {
        led_blink_led3_flash_steps,
        sizeof(led_blink_led3_flash_steps) / sizeof(led_blink_led3_flash_steps[0])
    },
    [LED_BLINK_PAIR_ALTERNATE] = {
        led_blink_pair_alternate_steps,
        sizeof(led_blink_pair_alternate_steps) / sizeof(led_blink_pair_alternate_steps[0])
    },
    [LED_BLINK_FILL_UP] = {
        led_blink_fill_up_steps,
        sizeof(led_blink_fill_up_steps) / sizeof(led_blink_fill_up_steps[0])
    },
    [LED_BLINK_DRAIN_DOWN] = {
        led_blink_drain_down_steps,
        sizeof(led_blink_drain_down_steps) / sizeof(led_blink_drain_down_steps[0])
    },
    [LED_BLINK_HEARTBEAT] = {
        led_blink_heartbeat_steps,
        sizeof(led_blink_heartbeat_steps) / sizeof(led_blink_heartbeat_steps[0])
    }
};

static const LedBlinkSequence* led_blink_sequence =
    &led_blink_sequences[LED_BLINK_ALTERNATE];
static uint8_t led_blink_index = 0;

// 切换到指定的自定义闪烁序列。
void LedBlinkSetSequence(const LedBlinkSequence* sequence)
{
    // 校验序列有效性并从第一步重新开始。
    if ((sequence == NULL) || (sequence->steps == NULL) || (sequence->length == 0)) {
        return;
    }

    led_blink_sequence = sequence;
    led_blink_index = 0;
}

// 切换到一个预设的闪烁模式。
void LedBlinkSetMode(LedBlinkMode mode)
{
    // 校验模式范围并复用序列切换逻辑。
    if (mode >= LED_BLINK_MODE_COUNT) {
        return;
    }

    LedBlinkSetSequence(&led_blink_sequences[mode]);
}

// 按当前闪烁序列刷新一次指示灯状态。
void LedBlinkTask(void)
{
    // 取出当前步骤，先全灭再点亮指定灯。
    uint32_t pins = led_blink_sequence->steps[led_blink_index];

    DL_GPIO_clearPins(LEDs_PORT, LEDS_ALL_PINS);
    if (pins != 0) {
        DL_GPIO_setPins(LEDs_PORT, pins);
    }

    led_blink_index++;
    if (led_blink_index >= led_blink_sequence->length) {
        led_blink_index = 0;
    }
}
