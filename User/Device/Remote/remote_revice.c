#include "remote_revice.h"

#include <stddef.h>

#include "bsp_uart.h"

#define CRSF_ADDRESS                 0xC8U  // CRSF 地址
#define CRSF_LEN_RC_CHANNELS         0x18U  // RC 通道数据长度
#define CRSF_TYPE_RC_CHANNELS_PACKED 0x16U  // RC 通道打包数据类型
#define CRSF_MAX_FRAME_SIZE          64U    // 最大帧长，字节

#define RC_CHANNEL_CENTER  992   // 通道中点，原始计数
#define RC_RIGHT_X_CENTER  960   // 右摇杆 X 中点，原始计数
#define RC_STICK_DEAD_ZONE 5     // 摇杆死区半宽，原始计数
#define RC_A_B_DEAD_ZONE   50    // CH5、CH8 死区半宽，原始计数
#define RC_GEAR_MID_MIN    594   // 其他三档开关的中档下边界
#define RC_GEAR_MID_MAX    1394  // 其他三档开关的中档上边界

static volatile uint8_t rc_rx_started;
static volatile bool rc_has_frame;

static uint8_t crsf_frame[CRSF_MAX_FRAME_SIZE];  // CRSF 组帧缓冲区
static uint8_t crsf_index;                       // 下一字节的写入位置
static uint16_t crsf_expected_size;              // 含地址和长度字段的预期帧长

volatile ELRS_t Elrs;

/*---------------------------------------------------------------启动和恢复 DMA 接收---------------------------------------------------------------*/
static void RC_Process_RxBuffer(const uint8_t *data, uint16_t len);

static void RC_Start_DMA(void)
{
    /* 错误回调可能先于启动函数返回，保留回调对重试标志的更新。 */
    rc_rx_started = 1U;
    if (BSP_UART_StartReceive(BSP_UART_REMOTE, RC_Process_RxBuffer) != BSP_OK)
    {
        rc_rx_started = 0U;
    }
}

static void RC_Reset_Crsf_Parser(void)
{
    crsf_index         = 0U;
    crsf_expected_size = 0U;
}

void RC_Receive(void)
{
    if (rc_rx_started == 0U)
    {
        RC_Reset_Crsf_Parser();
        RC_Start_DMA();
    }
}

bool RC_HasFrame(void)
{
    return rc_has_frame;
}

/*---------------------------------------------------------------处理摇杆、拨档、按键值----------------------------------------------------*/
static void RC_Gear_Change(int16_t *value, int16_t mid_min, int16_t mid_max)
{
    if (*value < mid_min)
    {
        *value = RC_GEAR_LOW;
    }
    else if (*value <= mid_max)
    {
        *value = RC_GEAR_MID;
    }
    else
    {
        *value = RC_GEAR_HIGH;
    }
}

static void RC_Key_Change(int16_t *value, int16_t threshold)
{
    *value = (*value > threshold) ? 1 : 0;
}

static void RC_Dead_Zone(int16_t *value)
{
    if ((*value >= -RC_STICK_DEAD_ZONE) && (*value <= RC_STICK_DEAD_ZONE))
    {
        *value = 0;
    }
}

/*-----------------------------------------------------------------------解析RC帧--------------------------------------------------------*/
static void RC_Frame_Analysis(const uint8_t *data_buff)
{
    if ((data_buff[0] != CRSF_ADDRESS) ||
        (data_buff[1] != CRSF_LEN_RC_CHANNELS) ||
        (data_buff[2] != CRSF_TYPE_RC_CHANNELS_PACKED))
    {
        return;
    }

    int16_t channels[16] = { 0 };  // 保留通道保持为 0
    channels[0]          = (int16_t)(((data_buff[3] >> 0) | (data_buff[4] << 8)) & 0x07FFU);
    channels[1]          = (int16_t)(((data_buff[4] >> 3) | (data_buff[5] << 5)) & 0x07FFU);
    channels[2]          = (int16_t)(((data_buff[5] >> 6) | (data_buff[6] << 2) | (data_buff[7] << 10)) & 0x07FFU);
    channels[3]          = (int16_t)(((data_buff[7] >> 1) | (data_buff[8] << 7)) & 0x07FFU);
    channels[4]          = (int16_t)(((data_buff[8] >> 4) | (data_buff[9] << 4)) & 0x07FFU);
    channels[5]          = (int16_t)(((data_buff[9] >> 7) | (data_buff[10] << 1) | (data_buff[11] << 9)) & 0x07FFU);
    channels[6]          = (int16_t)(((data_buff[11] >> 2) | (data_buff[12] << 6)) & 0x07FFU);
    channels[7]          = (int16_t)(((data_buff[12] >> 5) | (data_buff[13] << 3)) & 0x07FFU);
    channels[8]          = (int16_t)(((data_buff[14] >> 0) | (data_buff[15] << 8)) & 0x07FFU);
    channels[9]          = (int16_t)(((data_buff[15] >> 3) | (data_buff[16] << 5)) & 0x07FFU);
    channels[10]         = (int16_t)(((data_buff[16] >> 6) | (data_buff[17] << 2) | (data_buff[18] << 10)) & 0x07FFU);
    channels[11]         = (int16_t)(((data_buff[18] >> 1) | (data_buff[19] << 7)) & 0x07FFU);

    channels[0] -= RC_RIGHT_X_CENTER;
    channels[1] -= RC_CHANNEL_CENTER;
    channels[2] -= RC_CHANNEL_CENTER;
    channels[3] -= RC_CHANNEL_CENTER;
    channels[9] -= RC_CHANNEL_CENTER;
    channels[11] -= RC_CHANNEL_CENTER;

    RC_Gear_Change(&channels[5], RC_GEAR_MID_MIN, RC_GEAR_MID_MAX);
    RC_Gear_Change(&channels[6], RC_GEAR_MID_MIN, RC_GEAR_MID_MAX);
    RC_Gear_Change(&channels[8], RC_GEAR_MID_MIN, RC_GEAR_MID_MAX);

    RC_Dead_Zone(&channels[0]);
    RC_Dead_Zone(&channels[1]);
    RC_Dead_Zone(&channels[2]);
    RC_Dead_Zone(&channels[3]);

    RC_Key_Change(&channels[4], RC_CHANNEL_CENTER + RC_A_B_DEAD_ZONE);
    RC_Key_Change(&channels[7], RC_CHANNEL_CENTER + RC_A_B_DEAD_ZONE);
    RC_Key_Change(&channels[10], RC_CHANNEL_CENTER);

    for (uint8_t index = 0U; index < 16U; index++)
    {
        Elrs.ch[index] = channels[index];
    }
    rc_has_frame = true;
}

/*---------------------------------------------------按字节寻找帧头、读取长度并组装完整 CRSF 帧---------------------------------------------*/
static void RC_Process_RxByte(uint8_t byte)
{
    if (crsf_index == 0U)
    {
        if (byte == CRSF_ADDRESS)
        {
            crsf_frame[crsf_index++] = byte;
        }
        return;
    }

    crsf_frame[crsf_index++] = byte;

    if (crsf_index == 2U)
    {
        crsf_expected_size = (uint16_t)byte + 2U;
        if ((byte < 2U) || (crsf_expected_size > CRSF_MAX_FRAME_SIZE))
        {
            RC_Reset_Crsf_Parser();
        }
        return;
    }

    if (crsf_index >= crsf_expected_size)
    {
        RC_Frame_Analysis(crsf_frame);
        RC_Reset_Crsf_Parser();
    }
}

static void RC_Process_RxBuffer(const uint8_t *data, uint16_t len)
{
    if (data == NULL)
    {
        RC_Reset_Crsf_Parser();
        rc_has_frame  = false;
        rc_rx_started = 0U;
        return;
    }

    for (uint16_t index = 0U; index < len; index++)
    {
        RC_Process_RxByte(data[index]);
    }
}
