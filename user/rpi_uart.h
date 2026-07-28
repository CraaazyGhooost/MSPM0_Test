/*
 * 模块名称：树莓派串口通信接口
 * 功能说明：
 * - 声明固定长度二进制串口协议的接收接口。
 * - 用于把串口字节流解析成浮点值和标志位。
 *
 * 对外接口：
 * - RpiUartInit()：初始化串口接收状态机和中断。
 * - RpiUartReadPacket()：读取一帧解析完成的数据包。
 *
 * 调用流程：
 * 1. 初始化时调用 RpiUartInit()。
 * 2. 主循环中轮询 RpiUartReadPacket()。
 * 3. 收到完整数据包后读取 value、flag1、flag2。
 *
 * 注意事项：
 * - 当前主文件已不再使用该模块控制电机，但库文件可保留作后续扩展。
 * - 本模块接收的是固定长度二进制帧，不是文本命令。
 */
#ifndef RPI_UART_H
#define RPI_UART_H

#include <stdbool.h>
#include <stdint.h>

#define RPI_UART_FRAME_HEAD1 0x55U
#define RPI_UART_FRAME_HEAD2 0xAAU
#define RPI_UART_FRAME_LEN   9U

typedef struct{
    float value;
    uint8_t flag1;
    uint8_t flag2;
}RpiUartPacket;

// 初始化树莓派通信串口及其接收中断。
void RpiUartInit(void);
// 读取一帧已经解析完成的树莓派数据包。
bool RpiUartReadPacket(RpiUartPacket* packet);

#endif
