/*
 * 模块名称：JY901 陀螺仪接口
 * 功能说明：
 * - 声明 JY901 串口接收、姿态数据读取和周期读取标志。
 * - JY901 通过 UART_GYRO 接入，解析 0x55 开头的 11 字节数据帧。
 *
 * 对外接口：
 * - Jy901Init()：初始化接收状态并开启 UART_GYRO 接收中断。
 * - Jy901ReadData()：读取最近一次完整解析的数据。
 * - Jy901DataReady()：判断是否已经收到过有效姿态数据。
 *
 * 调用流程：
 * 1. 初始化阶段调用 Jy901Init()。
 * 2. 时间片周期置位 jy901_sample_pending。
 * 3. 主循环检测 jy901_sample_pending 后调用 Jy901ReadData()。
 *
 * 注意事项：
 * - 本模块不主动请求数据，默认 JY901 处于周期上报模式。
 * - UART 中断只负责收包解析，业务读取放在主循环。
 */
#ifndef JY901_H
#define JY901_H

#include <stdbool.h>
#include <stdint.h>

typedef struct{
    float acc_x_g;
    float acc_y_g;
    float acc_z_g;
    float gyro_x_dps;
    float gyro_y_dps;
    float gyro_z_dps;
    float roll_deg;
    float pitch_deg;
    float yaw_deg;
    float temperature_c;
}Jy901Data;

extern volatile bool jy901_sample_pending;

// 初始化 JY901 串口接收状态和中断。
void Jy901Init(void);
// 读取最近一次完整解析的 JY901 数据。
bool Jy901ReadData(Jy901Data* data);
// 判断当前是否已经收到过有效姿态数据。
bool Jy901DataReady(void);

#endif
