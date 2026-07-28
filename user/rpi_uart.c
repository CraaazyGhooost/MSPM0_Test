/*
 * 模块名称：树莓派串口通信实现
 * 功能说明：
 * - 实现固定帧格式的树莓派串口接收状态机。
 * - 负责收包、校验、解析和输出解析结果。
 *
 * 对外接口：
 * - RpiUartInit()：初始化内部状态并开启接收中断。
 * - RpiUartReadPacket()：读取一帧完整数据。
 *
 * 数据帧特点：
 * - 帧头固定为 0x55 0xAA。
 * - 总帧长固定为 RPI_UART_FRAME_LEN。
 * - 载荷中包含一个 float 数值和两个标志字节。
 * - 最后一个字节为校验和。
 *
 * 调用流程：
 * 1. 初始化时调用 RpiUartInit()。
 * 2. 中断中自动推进接收状态机。
 * 3. 主循环中调用 RpiUartReadPacket() 读取结果。
 *
 * 注意事项：
 * - 当前工程已改为优先使用 Debug UART 文本命令控制电机，该模块处于备用状态。
 */
#include "rpi_uart.h"

#include <string.h>

#include "ti_msp_dl_config.h"

typedef struct{
    uint8_t buf[RPI_UART_FRAME_LEN];
    uint32_t index;
    RpiUartPacket packet;
    volatile bool packet_ready;
}RpiUartContext;

static RpiUartContext rpi_uart;

// 计算一帧树莓派数据的简单校验和。
static uint8_t RpiUartChecksum(const uint8_t* buf)
{
    // 累加除校验位外的所有字节。
    uint32_t i;
    uint8_t sum;

    sum = 0U;
    for (i = 0; i < RPI_UART_FRAME_LEN - 1U; i++) {
        sum += buf[i];
    }

    return sum;
}

// 清空当前正在接收的树莓派数据帧状态。
static void RpiUartResetFrame(void)
{
    // 将接收下标复位到帧头位置。
    rpi_uart.index = 0U;
}

// 校验并解析一帧完整的树莓派数据。
static void RpiUartDecodeFrame(void)
{
    // 校验完整帧并提取载荷字段。
    if (rpi_uart.buf[RPI_UART_FRAME_LEN - 1U] != RpiUartChecksum(rpi_uart.buf)) {
        return;
    }

    memcpy(&rpi_uart.packet.value, &rpi_uart.buf[2], sizeof(float));
    rpi_uart.packet.flag1 = rpi_uart.buf[6];
    rpi_uart.packet.flag2 = rpi_uart.buf[7];
    rpi_uart.packet_ready = true;
}

// 按字节推进树莓派串口接收状态机。
static void RpiUartPushByte(uint8_t data)
{
    // 按固定帧头和长度推进接收状态。
    if (rpi_uart.index == 0U) {
        if (data != RPI_UART_FRAME_HEAD1) {
            return;
        }
    } else if (rpi_uart.index == 1U) {
        if (data != RPI_UART_FRAME_HEAD2) {
            rpi_uart.index = (data == RPI_UART_FRAME_HEAD1) ? 1U : 0U;
            if (rpi_uart.index == 1U) {
                rpi_uart.buf[0] = RPI_UART_FRAME_HEAD1;
            }
            return;
        }
    }

    rpi_uart.buf[rpi_uart.index++] = data;
    if (rpi_uart.index >= RPI_UART_FRAME_LEN) {
        RpiUartDecodeFrame();
        RpiUartResetFrame();
    }
}

// 初始化树莓派通信串口及其接收中断。
void RpiUartInit(void)
{
    // 初始化接收缓存、解析结果和串口中断。
    rpi_uart.index = 0U;
    rpi_uart.packet.value = 0.0f;
    rpi_uart.packet.flag1 = 0U;
    rpi_uart.packet.flag2 = 0U;
    rpi_uart.packet_ready = false;

    DL_UART_Main_enableInterrupt(UART_RPi_INST,
        DL_UART_MAIN_INTERRUPT_RX |
        DL_UART_MAIN_INTERRUPT_OVERRUN_ERROR |
        DL_UART_MAIN_INTERRUPT_FRAMING_ERROR |
        DL_UART_MAIN_INTERRUPT_PARITY_ERROR);
    NVIC_EnableIRQ(UART_RPi_INST_INT_IRQN);
}

// 读取一帧已经解析完成的树莓派数据包。
bool RpiUartReadPacket(RpiUartPacket* packet)
{
    // 如果有完整包，则拷贝给调用者并清除标志。
    if (!rpi_uart.packet_ready) {
        return false;
    }

    *packet = rpi_uart.packet;
    rpi_uart.packet_ready = false;

    return true;
}

// 处理树莓派串口接收和异常中断。
void UART_RPi_INST_IRQHandler(void)
{
    // 分发串口接收和错误中断。
    DL_UART_IIDX pending;
    uint8_t data;

    pending = DL_UART_Main_getPendingInterrupt(UART_RPi_INST);
    switch (pending) {
        case DL_UART_MAIN_IIDX_RX:
            data = DL_UART_Main_receiveData(UART_RPi_INST);
            RpiUartPushByte(data);
            break;
        case DL_UART_MAIN_IIDX_OVERRUN_ERROR:
        case DL_UART_MAIN_IIDX_FRAMING_ERROR:
        case DL_UART_MAIN_IIDX_PARITY_ERROR:
            (void) DL_UART_Main_receiveData(UART_RPi_INST);
            RpiUartResetFrame();
            break;
        default:
            break;
    }
}
