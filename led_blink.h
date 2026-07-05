/*
 * 模块名称：指示灯闪烁接口
 * 功能说明：
 * - 声明指示灯闪烁序列结构和模式切换接口。
 * - 支持预设多种闪烁形式，也支持外部传入自定义序列。
 *
 * 对外接口：
 * - LedBlinkSetMode()：切换到预设闪烁模式。
 * - LedBlinkSetSequence()：切换到自定义闪烁序列。
 * - LedBlinkTask()：按当前序列刷新一次 LED 状态。
 *
 * 注意事项：
 * - 序列中的每一步是 LEDs_PORT 上要点亮的 pin 掩码。
 * - 序列步骤为 0 时表示三个指示灯全部熄灭。
 *
 * 预设模式说明：
 * - LED_BLINK_ALTERNATE：单灯从 Led1 到 Led3 依次循环。
 * - LED_BLINK_ALL_FLASH：三个灯同时亮灭闪烁。
 * - LED_BLINK_LEFT_RIGHT：单灯从左到右再回到中间，形成往返效果。
 * - LED_BLINK_ALL_ON：三个灯保持常亮。
 * - LED_BLINK_ALL_OFF：三个灯保持熄灭。
 * - LED_BLINK_LED1_FLASH：仅 Led1 亮灭闪烁。
 * - LED_BLINK_LED2_FLASH：仅 Led2 亮灭闪烁。
 * - LED_BLINK_LED3_FLASH：仅 Led3 亮灭闪烁。
 * - LED_BLINK_PAIR_ALTERNATE：Led1+Led3 与 Led2 交替闪烁。
 * - LED_BLINK_FILL_UP：Led1、Led1+Led2、三灯全亮后循环。
 * - LED_BLINK_DRAIN_DOWN：三灯全亮、Led1+Led2、Led1 后循环。
 * - LED_BLINK_HEARTBEAT：三灯快速双闪后短暂停顿。
 */
#ifndef LED_BLINK_H
#define LED_BLINK_H

#include <stdint.h>

typedef enum {
    LED_BLINK_ALTERNATE = 0,
    LED_BLINK_ALL_FLASH,
    LED_BLINK_LEFT_RIGHT,
    LED_BLINK_ALL_ON,
    LED_BLINK_ALL_OFF,
    LED_BLINK_LED1_FLASH,
    LED_BLINK_LED2_FLASH,
    LED_BLINK_LED3_FLASH,
    LED_BLINK_PAIR_ALTERNATE,
    LED_BLINK_FILL_UP,
    LED_BLINK_DRAIN_DOWN,
    LED_BLINK_HEARTBEAT,
    LED_BLINK_MODE_COUNT
} LedBlinkMode;

typedef struct {
    const uint32_t* steps;
    uint8_t length;
} LedBlinkSequence;

void LedBlinkSetMode(LedBlinkMode mode);
void LedBlinkSetSequence(const LedBlinkSequence* sequence);
void LedBlinkTask(void);

#endif /* LED_BLINK_H */
