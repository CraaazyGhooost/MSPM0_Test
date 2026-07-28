/*
 * 模块名称：调试串口接口
 * 功能说明：
 * - 声明调试串口模块的对外接口。
 * - 支持周期发送调试变量，也支持接收文本命令控制电机。
 *
 * 对外接口：
 * - DebugUartInit()：初始化串口收发状态和接收中断。
 * - DebugUartSetChannel()：绑定一个调试变量通道。
 * - DebugUartSetChannelCount()：设置发送通道数量。
 * - DebugUartSend()：发送当前调试通道数据。
 * - DebugUartProcessCommands()：处理收到的一整行文本命令。
 * - DebugUartCommandPending()：判断是否存在待处理命令。
 *
 * 调用流程：
 * 1. 初始化阶段调用 DebugUartInit()。
 * 2. 绑定调试变量并设置通道数。
 * 3. 在周期任务中调用 DebugUartSend()。
 * 4. 在主循环中持续调用 DebugUartProcessCommands()。
 *
 * 注意事项：
 * - 命令以回车或换行结束，采用按行处理方式。
 * - 当前命令可设置电机速度环、寻迹位置环、IMU 姿态环、ZDT 步进驱动器和控制状态。
 */
#ifndef DEBUG_UART_H
#define DEBUG_UART_H

#include <stdbool.h>
#include <stdint.h>

#define DEBUG_UART_CH_MAX 8U

// 初始化调试串口的收发状态和接收中断。
void DebugUartInit(void);
// 绑定一个需要通过调试串口输出的通道变量。
void DebugUartSetChannel(uint32_t channel, const volatile float* value);
// 设置调试串口周期发送的通道数量。
void DebugUartSetChannelCount(uint32_t count);
// 按当前通道配置发送一帧调试数据。
void DebugUartSend(void);
// 处理已经收到的一整行文本调试命令。
void DebugUartProcessCommands(void);
// 判断当前是否有待处理的调试串口命令。
bool DebugUartCommandPending(void);

#endif
