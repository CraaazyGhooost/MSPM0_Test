/*
 * 模块名称：JY901 陀螺仪实现
 * 功能说明：
 * - 实现 JY901 串口协议接收状态机。
 * - 解析加速度、角速度和姿态角数据，并缓存最近一次有效结果。
 *
 * 对外接口：
 * - Jy901Init()：初始化内部状态并开启 UART_GYRO 中断。
 * - Jy901ReadData()：读取最近一次解析完成的数据。
 * - Jy901DataReady()：判断是否收到过有效姿态数据。
 *
 * 数据帧特点：
 * - 固定 11 字节帧，帧头 0x55。
 * - 第 2 字节为数据类型：0x51 加速度，0x52 角速度，0x53 姿态角。
 * - 最后 1 字节为前 10 字节累加和。
 *
 * 调用流程：
 * 1. 初始化时调用 Jy901Init()。
 * 2. 中断中自动接收并解析数据帧。
 * 3. 主循环中按 jy901_sample_pending 调用 Jy901ReadData()。
 *
 * 注意事项：
 * - 姿态角单位为度，角速度单位为度/秒，加速度单位为 g。
 * - temperature_c 保存最近一帧附带的温度值。
 */
#include "jy901.h"

#include "ti_msp_dl_config.h"

#define JY901_FRAME_HEAD       0x55U
#define JY901_FRAME_LEN        11U
#define JY901_FRAME_ACC        0x51U
#define JY901_FRAME_GYRO       0x52U
#define JY901_FRAME_ANGLE      0x53U

#define JY901_ACC_SCALE        (16.0f / 32768.0f)
#define JY901_GYRO_SCALE       (2000.0f / 32768.0f)
#define JY901_ANGLE_SCALE      (180.0f / 32768.0f)
#define JY901_TEMP_SCALE       (1.0f / 100.0f)

typedef struct{
    uint8_t buf[JY901_FRAME_LEN];
    uint32_t index;
    Jy901Data data;
    volatile bool data_ready;
}Jy901Context;

volatile bool jy901_sample_pending;

static Jy901Context jy901;

// 计算 JY901 数据帧校验和。
static uint8_t Jy901Checksum(const uint8_t* buf)
{
    uint32_t i;
    uint8_t sum;

    sum = 0U;
    for (i = 0U; i < JY901_FRAME_LEN - 1U; i++) {
        sum += buf[i];
    }

    return sum;
}

// 按小端格式读取有符号 16 位数据。
static int16_t Jy901ReadInt16(const uint8_t* buf, uint32_t offset)
{
    uint16_t value;

    value = (uint16_t) buf[offset] | ((uint16_t) buf[offset + 1U] << 8);

    return (int16_t) value;
}

// 清空当前接收帧状态。
static void Jy901ResetFrame(void)
{
    jy901.index = 0U;
}

// 校验并解析一帧完整的 JY901 数据。
static void Jy901DecodeFrame(void)
{
    uint8_t frame_type;
    float raw_x;
    float raw_y;
    float raw_z;
    float raw_temp;

    if (jy901.buf[JY901_FRAME_LEN - 1U] != Jy901Checksum(jy901.buf)) {
        return;
    }

    frame_type = jy901.buf[1];
    raw_x = (float) Jy901ReadInt16(jy901.buf, 2U);
    raw_y = (float) Jy901ReadInt16(jy901.buf, 4U);
    raw_z = (float) Jy901ReadInt16(jy901.buf, 6U);
    raw_temp = (float) Jy901ReadInt16(jy901.buf, 8U);

    if (frame_type == JY901_FRAME_ACC) {
        jy901.data.acc_x_g = raw_x * JY901_ACC_SCALE;
        jy901.data.acc_y_g = raw_y * JY901_ACC_SCALE;
        jy901.data.acc_z_g = raw_z * JY901_ACC_SCALE;
        jy901.data.temperature_c = raw_temp * JY901_TEMP_SCALE;
    } else if (frame_type == JY901_FRAME_GYRO) {
        jy901.data.gyro_x_dps = raw_x * JY901_GYRO_SCALE;
        jy901.data.gyro_y_dps = raw_y * JY901_GYRO_SCALE;
        jy901.data.gyro_z_dps = raw_z * JY901_GYRO_SCALE;
        jy901.data.temperature_c = raw_temp * JY901_TEMP_SCALE;
    } else if (frame_type == JY901_FRAME_ANGLE) {
        jy901.data.roll_deg = raw_x * JY901_ANGLE_SCALE;
        jy901.data.pitch_deg = raw_y * JY901_ANGLE_SCALE;
        jy901.data.yaw_deg = raw_z * JY901_ANGLE_SCALE;
        jy901.data.temperature_c = raw_temp * JY901_TEMP_SCALE;
        jy901.data_ready = true;
    }
}

// 按字节推进 JY901 接收状态机。
static void Jy901PushByte(uint8_t data)
{
    if (jy901.index == 0U) {
        if (data != JY901_FRAME_HEAD) {
            return;
        }
    }

    jy901.buf[jy901.index++] = data;
    if (jy901.index >= JY901_FRAME_LEN) {
        Jy901DecodeFrame();
        Jy901ResetFrame();
    }
}

// 初始化 JY901 串口接收状态和中断。
void Jy901Init(void)
{
    jy901.index = 0U;
    jy901.data.acc_x_g = 0.0f;
    jy901.data.acc_y_g = 0.0f;
    jy901.data.acc_z_g = 0.0f;
    jy901.data.gyro_x_dps = 0.0f;
    jy901.data.gyro_y_dps = 0.0f;
    jy901.data.gyro_z_dps = 0.0f;
    jy901.data.roll_deg = 0.0f;
    jy901.data.pitch_deg = 0.0f;
    jy901.data.yaw_deg = 0.0f;
    jy901.data.temperature_c = 0.0f;
    jy901.data_ready = false;
    jy901_sample_pending = false;

    DL_UART_Main_enableInterrupt(UART_GYRO_INST,
        DL_UART_MAIN_INTERRUPT_RX |
        DL_UART_MAIN_INTERRUPT_OVERRUN_ERROR |
        DL_UART_MAIN_INTERRUPT_FRAMING_ERROR |
        DL_UART_MAIN_INTERRUPT_PARITY_ERROR);
    NVIC_EnableIRQ(UART_GYRO_INST_INT_IRQN);
}

// 读取最近一次完整解析的 JY901 数据。
bool Jy901ReadData(Jy901Data* data)
{
    if ((data == 0) || !jy901.data_ready) {
        return false;
    }

    *data = jy901.data;

    return true;
}

// 判断当前是否已经收到过有效姿态数据。
bool Jy901DataReady(void)
{
    return jy901.data_ready;
}

// 处理 JY901 串口接收和异常中断。
void UART_GYRO_INST_IRQHandler(void)
{
    DL_UART_IIDX pending;
    uint8_t data;

    pending = DL_UART_Main_getPendingInterrupt(UART_GYRO_INST);
    switch (pending) {
        case DL_UART_MAIN_IIDX_RX:
            data = DL_UART_Main_receiveData(UART_GYRO_INST);
            Jy901PushByte(data);
            break;
        case DL_UART_MAIN_IIDX_OVERRUN_ERROR:
        case DL_UART_MAIN_IIDX_FRAMING_ERROR:
        case DL_UART_MAIN_IIDX_PARITY_ERROR:
            (void) DL_UART_Main_receiveData(UART_GYRO_INST);
            Jy901ResetFrame();
            break;
        default:
            break;
    }
}
