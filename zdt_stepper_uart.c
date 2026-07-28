/*
 * ZDT Emm V5.0 stepper driver UART implementation.
 *
 * Frame checksum mode is the fixed 0x6B mode used by the referenced TTL
 * serial protocol. RX acknowledgements are not parsed here because UART_GYRO
 * RX is already owned by jy901.c.
 */
#include "zdt_stepper_uart.h"

#include "ti_msp_dl_config.h"

#define ZDT_STEPPER_FUNC_ENABLE             0xF3U
#define ZDT_STEPPER_FUNC_SPEED              0xF6U
#define ZDT_STEPPER_FUNC_POSITION           0xFDU
#define ZDT_STEPPER_FUNC_STOP               0xFEU
#define ZDT_STEPPER_FUNC_SYNC_MOVE          0xFFU
#define ZDT_STEPPER_FUNC_CLEAR_POSITION     0x0AU
#define ZDT_STEPPER_FUNC_CLEAR_STALL        0x0EU

#define ZDT_STEPPER_SUB_ENABLE              0xABU
#define ZDT_STEPPER_SUB_STOP                0x98U
#define ZDT_STEPPER_SUB_SYNC_MOVE           0x66U
#define ZDT_STEPPER_SUB_CLEAR_POSITION      0x6DU
#define ZDT_STEPPER_SUB_CLEAR_STALL         0x52U

#define ZDT_STEPPER_CHECKSUM_FIXED          0x6BU

static bool ZdtStepperIsDirectionValid(ZdtStepperDirection direction)
{
    return (direction == ZDT_STEPPER_DIR_CW) ||
        (direction == ZDT_STEPPER_DIR_CCW);
}

static bool ZdtStepperIsPositionModeValid(ZdtStepperPositionMode mode)
{
    return (mode == ZDT_STEPPER_POS_RELATIVE) ||
        (mode == ZDT_STEPPER_POS_ABSOLUTE);
}

static uint8_t ZdtStepperBoolToByte(bool value)
{
    return value ? 0x01U : 0x00U;
}

static uint16_t ZdtStepperAbsInt16ToU16(int16_t value)
{
    if (value < 0) {
        return (uint16_t) (-(int32_t) value);
    }

    return (uint16_t) value;
}

static uint32_t ZdtStepperAbsInt32ToU32(int32_t value)
{
    if (value < 0) {
        return (uint32_t) (-(value + 1)) + 1U;
    }

    return (uint32_t) value;
}

static ZdtStepperDirection ZdtStepperDirectionFromInt16(int16_t value)
{
    return (value < 0) ? ZDT_STEPPER_DIR_CCW : ZDT_STEPPER_DIR_CW;
}

static ZdtStepperDirection ZdtStepperDirectionFromInt32(int32_t value)
{
    return (value < 0) ? ZDT_STEPPER_DIR_CCW : ZDT_STEPPER_DIR_CW;
}

static void ZdtStepperWriteU16Be(uint8_t* frame, uint32_t offset,
    uint16_t value)
{
    frame[offset] = (uint8_t) (value >> 8);
    frame[offset + 1U] = (uint8_t) value;
}

static void ZdtStepperWriteU32Be(uint8_t* frame, uint32_t offset,
    uint32_t value)
{
    frame[offset] = (uint8_t) (value >> 24);
    frame[offset + 1U] = (uint8_t) (value >> 16);
    frame[offset + 2U] = (uint8_t) (value >> 8);
    frame[offset + 3U] = (uint8_t) value;
}

static void ZdtStepperSendFrame(const uint8_t* frame, uint32_t length)
{
    uint32_t i;

    for (i = 0U; i < length; i++) {
        DL_UART_Main_transmitDataBlocking(UART_GYRO_INST, frame[i]);
    }
}

void ZdtStepperUartInit(void)
{
    /*
     * SYSCFG_DL_init() configures UART_GYRO_INST. JY901 owns RX interrupt
     * parsing; this module only sends command frames.
     */
}

bool ZdtStepperEnable(uint8_t motor_addr, bool enable, bool sync)
{
    uint8_t frame[6];

    frame[0] = motor_addr;
    frame[1] = ZDT_STEPPER_FUNC_ENABLE;
    frame[2] = ZDT_STEPPER_SUB_ENABLE;
    frame[3] = ZdtStepperBoolToByte(enable);
    frame[4] = ZdtStepperBoolToByte(sync);
    frame[5] = ZDT_STEPPER_CHECKSUM_FIXED;

    ZdtStepperSendFrame(frame, sizeof(frame));

    return true;
}

bool ZdtStepperSetSpeed(uint8_t motor_addr, int16_t speed_rpm)
{
    return ZdtStepperSetSpeedEx(motor_addr, speed_rpm,
        ZDT_STEPPER_DEFAULT_ACCEL, false);
}

bool ZdtStepperSetSpeedEx(uint8_t motor_addr, int16_t speed_rpm,
    uint8_t acceleration, bool sync)
{
    return ZdtStepperSetSpeedRaw(motor_addr,
        ZdtStepperDirectionFromInt16(speed_rpm),
        ZdtStepperAbsInt16ToU16(speed_rpm), acceleration, sync);
}

bool ZdtStepperSetSpeedRaw(uint8_t motor_addr,
    ZdtStepperDirection direction, uint16_t speed_rpm,
    uint8_t acceleration, bool sync)
{
    uint8_t frame[8];

    if (!ZdtStepperIsDirectionValid(direction)) {
        return false;
    }

    frame[0] = motor_addr;
    frame[1] = ZDT_STEPPER_FUNC_SPEED;
    frame[2] = (uint8_t) direction;
    ZdtStepperWriteU16Be(frame, 3U, speed_rpm);
    frame[5] = acceleration;
    frame[6] = ZdtStepperBoolToByte(sync);
    frame[7] = ZDT_STEPPER_CHECKSUM_FIXED;

    ZdtStepperSendFrame(frame, sizeof(frame));

    return true;
}

bool ZdtStepperSetTargetPosition(uint8_t motor_addr,
    int32_t target_pulses, uint16_t speed_rpm)
{
    return ZdtStepperMoveAbsolute(motor_addr, target_pulses, speed_rpm,
        ZDT_STEPPER_DEFAULT_ACCEL, false);
}

bool ZdtStepperMoveAbsolute(uint8_t motor_addr, int32_t target_pulses,
    uint16_t speed_rpm, uint8_t acceleration, bool sync)
{
    return ZdtStepperSetPositionEx(motor_addr, target_pulses, speed_rpm,
        acceleration, ZDT_STEPPER_POS_ABSOLUTE, sync);
}

bool ZdtStepperMoveRelative(uint8_t motor_addr, int32_t pulses,
    uint16_t speed_rpm, uint8_t acceleration, bool sync)
{
    return ZdtStepperSetPositionEx(motor_addr, pulses, speed_rpm,
        acceleration, ZDT_STEPPER_POS_RELATIVE, sync);
}

bool ZdtStepperSetPositionEx(uint8_t motor_addr, int32_t position_pulses,
    uint16_t speed_rpm, uint8_t acceleration,
    ZdtStepperPositionMode mode, bool sync)
{
    return ZdtStepperSetPositionRaw(motor_addr,
        ZdtStepperDirectionFromInt32(position_pulses),
        speed_rpm, acceleration, ZdtStepperAbsInt32ToU32(position_pulses),
        mode, sync);
}

bool ZdtStepperSetPositionRaw(uint8_t motor_addr,
    ZdtStepperDirection direction, uint16_t speed_rpm,
    uint8_t acceleration, uint32_t position_pulses,
    ZdtStepperPositionMode mode, bool sync)
{
    uint8_t frame[13];

    if (!ZdtStepperIsDirectionValid(direction) ||
        !ZdtStepperIsPositionModeValid(mode)) {
        return false;
    }

    frame[0] = motor_addr;
    frame[1] = ZDT_STEPPER_FUNC_POSITION;
    frame[2] = (uint8_t) direction;
    ZdtStepperWriteU16Be(frame, 3U, speed_rpm);
    frame[5] = acceleration;
    ZdtStepperWriteU32Be(frame, 6U, position_pulses);
    frame[10] = (uint8_t) mode;
    frame[11] = ZdtStepperBoolToByte(sync);
    frame[12] = ZDT_STEPPER_CHECKSUM_FIXED;

    ZdtStepperSendFrame(frame, sizeof(frame));

    return true;
}

bool ZdtStepperStop(uint8_t motor_addr, bool sync)
{
    uint8_t frame[5];

    frame[0] = motor_addr;
    frame[1] = ZDT_STEPPER_FUNC_STOP;
    frame[2] = ZDT_STEPPER_SUB_STOP;
    frame[3] = ZdtStepperBoolToByte(sync);
    frame[4] = ZDT_STEPPER_CHECKSUM_FIXED;

    ZdtStepperSendFrame(frame, sizeof(frame));

    return true;
}

bool ZdtStepperSyncMove(uint8_t motor_addr)
{
    uint8_t frame[4];

    frame[0] = motor_addr;
    frame[1] = ZDT_STEPPER_FUNC_SYNC_MOVE;
    frame[2] = ZDT_STEPPER_SUB_SYNC_MOVE;
    frame[3] = ZDT_STEPPER_CHECKSUM_FIXED;

    ZdtStepperSendFrame(frame, sizeof(frame));

    return true;
}

bool ZdtStepperClearPosition(uint8_t motor_addr)
{
    uint8_t frame[4];

    frame[0] = motor_addr;
    frame[1] = ZDT_STEPPER_FUNC_CLEAR_POSITION;
    frame[2] = ZDT_STEPPER_SUB_CLEAR_POSITION;
    frame[3] = ZDT_STEPPER_CHECKSUM_FIXED;

    ZdtStepperSendFrame(frame, sizeof(frame));

    return true;
}

bool ZdtStepperClearStallProtection(uint8_t motor_addr)
{
    uint8_t frame[4];

    frame[0] = motor_addr;
    frame[1] = ZDT_STEPPER_FUNC_CLEAR_STALL;
    frame[2] = ZDT_STEPPER_SUB_CLEAR_STALL;
    frame[3] = ZDT_STEPPER_CHECKSUM_FIXED;

    ZdtStepperSendFrame(frame, sizeof(frame));

    return true;
}
