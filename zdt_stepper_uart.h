/*
 * ZDT Emm V5.0 stepper driver UART interface.
 *
 * The module sends TTL UART command frames through UART_GYRO_INST, which is
 * already initialized by SysConfig and shared with the JY901 module.
 */
#ifndef ZDT_STEPPER_UART_H
#define ZDT_STEPPER_UART_H

#include <stdbool.h>
#include <stdint.h>

#define ZDT_STEPPER_BROADCAST_ADDR      (0U)
#define ZDT_STEPPER_DEFAULT_ACCEL       (0U)

typedef enum {
    ZDT_STEPPER_DIR_CW = 0x00U,
    ZDT_STEPPER_DIR_CCW = 0x01U
} ZdtStepperDirection;

typedef enum {
    ZDT_STEPPER_POS_RELATIVE = 0x00U,
    ZDT_STEPPER_POS_ABSOLUTE = 0x01U
} ZdtStepperPositionMode;

void ZdtStepperUartInit(void);

bool ZdtStepperEnable(uint8_t motor_addr, bool enable, bool sync);

bool ZdtStepperSetSpeed(uint8_t motor_addr, int16_t speed_rpm);
bool ZdtStepperSetSpeedEx(uint8_t motor_addr, int16_t speed_rpm,
    uint8_t acceleration, bool sync);
bool ZdtStepperSetSpeedRaw(uint8_t motor_addr, ZdtStepperDirection direction,
    uint16_t speed_rpm, uint8_t acceleration, bool sync);

bool ZdtStepperSetTargetPosition(uint8_t motor_addr,
    int32_t target_pulses, uint16_t speed_rpm);
bool ZdtStepperMoveAbsolute(uint8_t motor_addr, int32_t target_pulses,
    uint16_t speed_rpm, uint8_t acceleration, bool sync);
bool ZdtStepperMoveRelative(uint8_t motor_addr, int32_t pulses,
    uint16_t speed_rpm, uint8_t acceleration, bool sync);
bool ZdtStepperSetPositionEx(uint8_t motor_addr, int32_t position_pulses,
    uint16_t speed_rpm, uint8_t acceleration,
    ZdtStepperPositionMode mode, bool sync);
bool ZdtStepperSetPositionRaw(uint8_t motor_addr,
    ZdtStepperDirection direction, uint16_t speed_rpm,
    uint8_t acceleration, uint32_t position_pulses,
    ZdtStepperPositionMode mode, bool sync);

bool ZdtStepperStop(uint8_t motor_addr, bool sync);
bool ZdtStepperSyncMove(uint8_t motor_addr);
bool ZdtStepperClearPosition(uint8_t motor_addr);
bool ZdtStepperClearStallProtection(uint8_t motor_addr);

#endif /* ZDT_STEPPER_UART_H */
