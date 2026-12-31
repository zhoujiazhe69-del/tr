/* F407 HC04 调参，USART3 默认 9600 8N1，每 2 ms 调用 hc04_run()。
 * 1 选天空 DM 调参，2 看大地曲线，5/6 分别使能或失能天空/大地 DM。
 * 滑块 1/2/3 调天空 MIT Kp/Kd 和旋转速度，大地固定增益且无前馈。
 * 7/8 分别切换大地开合/天空旋转，9 请求 M3508 抬升第 3 档。
 * M3508 接 CAN1，两台 DM 共用 CAN2，调参期间本模块独占被测电机。
 * 按键支持 [k,1,d][k,1,u] 或单个 ASCII 数字。参数只改 RAM。
 * HC04_TX_JUSTFLOAT=1 时改发 JustFloat，接收指令格式相同。
 */

#if defined(STM32F407xx)

#include "hc04.h"

#include <ctype.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "Arm_control.h"
#include "bsp_time.h"
#include "bsp_types.h"
#include "bsp_uart.h"
#include "dji_motor.h"
#include "dm_motor.h"
#include "lift.h"
#include "usart.h"

#ifndef HC04_BAUD
#define HC04_BAUD 9600U
#endif

#ifndef HC04_TX_JUSTFLOAT
#define HC04_TX_JUSTFLOAT 0
#endif

#define HC04_PERIOD_MS           2U
#define HC04_FEEDBACK_MS         100U
#define HC04_MODE_DELAY_MS       5U  // 等待电机应用新的控制模式
#define HC04_DISPLAY_MS          350U
#define HC04_PLOT_MS             60U   // 9600 波特率下与显示数据共用 USART3
#define HC04_JUSTFLOAT_MS        50U   // 6 路，每帧 28 字节
#define HC04_KEY_REARM_MS        100U  // 只发按下时，同一按键再次触发的最小间隔
#define HC04_TEXT_KEY_IDLE_MS    20U   // 无换行的纯文本按键以串口空闲分隔
#define HC04_RX_SIZE             256U
#define HC04_KD_MIN              0.05f  // 位置控制保留正阻尼
#define HC04_KD_MAX              5.0f   // MIT Kd 编码上限
#define HC04_SKY_KP_MAX          40.0f
#define HC04_SKY_SPEED_MIN_RAD_S 1.0f
#define HC04_SKY_SPEED_MAX_RAD_S 5.0f

typedef enum
{
    HC04_DM_OFF,
    HC04_DM_PREPARE,
    HC04_DM_WAIT_POSITION,
    HC04_DM_RUNNING,
    HC04_DM_STOPPING
} Hc04_DmState_e;

typedef enum
{
    HC04_SKY_DM,
    HC04_GROUND_DM,
    HC04_PROFILE_COUNT
} Hc04_Profile_e;

typedef struct
{
    const char *name;
    BSP_CAN_Bus_e bus;
    uint32_t id;
    uint32_t model_id;
    float kp;
    float kd;
    float kp_max;
    Hc04_DmState_e state;
    bool mode_sent;
    bool feedback_id_requested;
    volatile uint16_t feedback_id;
    bool moving;
    bool forward;
    uint32_t state_ms;
    uint32_t command_ms;
    float reference_rad;
    float hold_rad;
} Hc04_Dm_t;

typedef struct
{
    DJI_Motor_t *motor;
    uint32_t frames;
    uint32_t rx_ms;
} Hc04_Dji_t;

static Hc04_Dm_t dm_profiles[] = {
    [HC04_SKY_DM] = {
        .name        = "SKY DM",
        .bus         = SKY_ARM_DM_CAN,
        .id          = SKY_ARM_DM_ID,
        .model_id    = DM4310_ID,
        .feedback_id = DMReturn_ID,
        .kp          = SKY_ARM_DM_MIT_KP,
        .kd          = SKY_ARM_DM_MIT_KD,
        .kp_max      = HC04_SKY_KP_MAX,
    },
    [HC04_GROUND_DM] = {
        .name        = "GROUND DM",
        .bus         = GROUND_CAN,
        .id          = GROUND_ID,
        .model_id    = DM4340p1_ID,
        .feedback_id = DMReturn_ID,
        .kp          = GROUND_KP,
        .kd          = GROUND_MIT_KD,
    },
};

static Hc04_Dji_t m3508;
static uint8_t lift_id = LIFT2_ID;  // 与遥控共用二级抬升电调 ID
static bool lift_requested;

static bool initialized;
static Hc04_Profile_e selected = HC04_SKY_DM;
static uint16_t pressed;
static uint32_t key_down_ms[10];
static uint8_t last_key;
static uint32_t control_ms;
static uint32_t display_ms;
static uint32_t plot_ms;
static Hc04_Profile_e plot_profile = HC04_PROFILE_COUNT;
static const char *status          = "READY";

static uint8_t rx[HC04_RX_SIZE];
static volatile uint16_t rx_read;
static volatile uint16_t rx_write;
static volatile bool rx_error;
static volatile bool rx_needs_restart;
static volatile uint32_t rx_bytes;
static char packet[48];
static size_t packet_size;
static bool packet_open;
static bool packet_invalid;
static char text_key;
static bool text_invalid;
static uint32_t text_rx_ms;

static char tx[224];
static volatile uint16_t tx_size;
static volatile uint16_t tx_sent;

BSP_Status hc04_set_dm(BSP_CAN_Bus_e bus, uint32_t id)
{
    if (initialized)
    {
        return BSP_BUSY;
    }
    /* 公共驱动以设备 ID 存反馈，同一 ID 不能同时用于两个调参对象。 */
    if ((bus != MOTOR_DM_CAN) ||
        ((id != 0U) && ((id == SKY_ARM_DM_ID) || (DM_Motor_Get_Config(id) == NULL))))
    {
        return BSP_INVALID_ARGUMENT;
    }
    dm_profiles[HC04_GROUND_DM].bus = bus;
    dm_profiles[HC04_GROUND_DM].id  = id;
    return BSP_OK;
}

BSP_Status hc04_set_m3508(BSP_CAN_Bus_e bus, uint8_t id)
{
    if (initialized)
    {
        return BSP_BUSY;
    }
    if ((bus != LIFT_CAN) || (id > 8U))
    {
        return BSP_INVALID_ARGUMENT;
    }
    lift_id = id;
    return BSP_OK;
}

static void hc04_dm_feedback(BSP_CAN_Bus_e bus, const BSP_CAN_Frame_t *frame)
{
    if (frame->length != 8U)
    {
        return;
    }

    const uint8_t *data = frame->data;
    for (unsigned int i = 0U; i < HC04_PROFILE_COUNT; i++)
    {
        Hc04_Dm_t *dm = &dm_profiles[i];
        if ((dm->id == 0U) || (bus != dm->bus) || ((data[0] & 0x0FU) != dm->id))
        {
            continue;
        }

        /* 寄存器应答与反馈共用 MST_ID，跳过应答中的位置和力矩字段。 */
        if ((data[0] == dm->id) && (data[1] == 0U) &&
            ((data[2] == 0x33U) || (data[2] == 0x55U)))
        {
            if ((data[2] == 0x55U) && (data[3] == DM_REG_CTRL_MODE) &&
                (data[4] == DM_Mode_MIT) && (data[5] == 0U) && (data[6] == 0U) && (data[7] == 0U))
            {
                dm->feedback_id = (uint16_t)frame->id;
            }
            else if ((data[2] == 0x33U) && (data[3] == DM_REG_MST_ID))
            {
                const uint32_t id = (uint32_t)data[4] | ((uint32_t)data[5] << 8) |
                                    ((uint32_t)data[6] << 16) | ((uint32_t)data[7] << 24);
                if (id == frame->id)
                {
                    dm->feedback_id = (uint16_t)id;
                }
            }
        }
        else if (frame->id == dm->feedback_id)
        {
            CAN_Motor_DM_Feedback_Update(bus, &dm_motor, data);
        }
        return;
    }
}

static bool hc04_read_dm(const Hc04_Dm_t *dm, DM_Motor_msg *feedback)
{
    return DM_Motor_Get_Feedback(dm->bus, dm->id, feedback);
}

static bool hc04_dji_has_feedback(const Hc04_Dji_t *dji, uint32_t now)
{
    return (dji->frames != 0U) && (now - dji->rx_ms < HC04_FEEDBACK_MS);
}

/* 调用者只在 USART3 发送缓冲空闲时写入 tx。 */
static bool hc04_start_tx(int size)
{
    if ((size <= 0) || ((size_t)size >= sizeof(tx)))
    {
        return false;
    }
    tx_sent = 0U;
    tx_size = (uint16_t)size;
    __DMB();
    USART3->CR1 |= USART_CR1_TXEIE;
    return true;
}

static void hc04_uart_rx(const uint8_t *data, uint16_t length)
{
    if (data == NULL)
    {
        rx_error         = true;
        rx_needs_restart = true;
        return;
    }
    for (uint16_t i = 0U; i < length; ++i)
    {
        uint16_t next = (uint16_t)((rx_write + 1U) % HC04_RX_SIZE);
        if (next == rx_read)
        {
            rx_error = true;
            break;
        }
        rx[rx_write] = data[i];
        rx_write     = next;
        rx_bytes++;
    }
}

void USART3_IRQHandler(void)
{
    const uint32_t rx_events = USART_SR_IDLE | USART_SR_ORE | USART_SR_FE | USART_SR_NE | USART_SR_PE;
    if ((USART3->SR & rx_events) != 0U)
    {
        /* HAL 只处理 DMA 接收事件，TXE 仍由下面的显示/绘图发送缓冲处理。 */
        uint32_t tx_irq = USART3->CR1 & USART_CR1_TXEIE;
        USART3->CR1 &= ~USART_CR1_TXEIE;
        HAL_UART_IRQHandler(&huart3);
        USART3->CR1 |= tx_irq;
    }

    if (((USART3->SR & USART_SR_TXE) != 0U) && ((USART3->CR1 & USART_CR1_TXEIE) != 0U))
    {
        if (tx_sent < tx_size)
        {
            USART3->DR = (uint8_t)tx[tx_sent++];
        }
        if (tx_sent == tx_size)
        {
            USART3->CR1 &= ~USART_CR1_TXEIE;
        }
    }
}

BSP_Status hc04_init(void)
{
    if (initialized)
    {
        return BSP_OK;
    }
    if (huart3.Instance != USART3)
    {
        return BSP_ERROR;
    }
    if ((huart3.RxState != HAL_UART_STATE_READY) || (huart3.gState != HAL_UART_STATE_READY))
    {
        return BSP_BUSY;
    }

    /* 调参专用回调还需识别达妙寄存器应答。 */
    if ((DJI_Motor_InitBus(MOTOR_DJI_CAN) != BSP_CAN_OK) ||
        (BSP_CAN_RegisterRxCallback(MOTOR_DM_CAN, hc04_dm_feedback) != BSP_CAN_OK))
    {
        return BSP_ERROR;
    }

    if ((BSP_CAN_Start(MOTOR_DJI_CAN) != BSP_CAN_OK) ||
        (BSP_CAN_Start(MOTOR_DM_CAN) != BSP_CAN_OK))
    {
        return BSP_ERROR;
    }

    huart3.Init.BaudRate = HC04_BAUD;
    if (HAL_UART_Init(&huart3) != HAL_OK)
    {
        return BSP_ERROR;
    }
    HAL_NVIC_SetPriority(USART3_IRQn, 5U, 0U);
    HAL_NVIC_ClearPendingIRQ(USART3_IRQn);
    HAL_NVIC_EnableIRQ(USART3_IRQn);
    BSP_Status uart_status = BSP_UART_StartReceive(BSP_UART_DEBUG, hc04_uart_rx);
    if (uart_status != BSP_OK)
    {
        return uart_status;
    }

    m3508.motor = second_lift_init_motor(lift_id);
    second_lift_stop();
    const Hc04_Dm_t *sky = &dm_profiles[HC04_SKY_DM];
    sky_dm_set_mit_gains(sky->kp, sky->kd);
    sky_dm_set_speed_limit(SKY_ARM_DM_MAX_RAD_S);
    initialized = true;
    return BSP_OK;
}

static void hc04_read_dji(Hc04_Dji_t *dji, uint32_t now)
{
    if (dji->motor == NULL)
    {
        return;
    }
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    uint32_t frames = dji->motor->feedback_count;
    __set_PRIMASK(mask);
    if (frames != dji->frames)
    {
        dji->frames = frames;
        dji->rx_ms  = now;
    }
}

static void hc04_stop_dm(Hc04_Dm_t *dm, const char *reason)
{
    dm->moving  = false;
    dm->forward = false;
    dm->state   = HC04_DM_STOPPING;
    status      = reason;
}

static void hc04_toggle_enable(Hc04_Dm_t *dm, bool sky)
{
    if (dm->id == 0U)
    {
        status = "DM NOT CONFIGURED";
        return;
    }
    if (dm->state == HC04_DM_STOPPING)
    {
        return;
    }
    if (dm->state != HC04_DM_OFF)
    {
        hc04_stop_dm(dm, "DM STOP");
        return;
    }

    if (sky)
    {
        sky_dm_bind_enabled(dm->bus, dm->id);
    }
    else if (DM_Motor_Set_Config(dm->bus, dm->id, DM_Motor_Get_Config(dm->model_id)) != BSP_CAN_OK)
    {
        status = "DM CONFIG ERROR";
        return;
    }

    dm->mode_sent             = false;
    dm->feedback_id_requested = false;
    dm->moving                = false;
    dm->forward               = false;
    dm->state                 = HC04_DM_PREPARE;
    status                    = "DM ENABLING";
}

static void hc04_start_motion(Hc04_Dm_t *dm, bool motor_disabled)
{
    if (motor_disabled)
    {
        (void)DM_Start(dm->bus, DM_Mode_MIT, dm->id);
    }
    status = dm->forward ? "MOVE OUT" : "MOVE BACK";
}

static void hc04_toggle_motion(Hc04_Dm_t *dm)
{
    if ((dm->state == HC04_DM_OFF) || (dm->state == HC04_DM_STOPPING))
    {
        status = "ENABLE DM FIRST";
        return;
    }
    dm->forward = !dm->forward;
    dm->moving  = true;
    if (dm->state == HC04_DM_RUNNING)
    {
        DM_Motor_msg feedback;
        const bool motor_disabled = hc04_read_dm(dm, &feedback) && (feedback.ERR == 0U);
        hc04_start_motion(dm, motor_disabled);
    }
}

static void hc04_key(uint8_t key, const char *event, uint32_t now)
{
    const uint16_t mask = (uint16_t)(1U << key);
    if ((strcmp(event, "u") == 0) || (strcmp(event, "up") == 0))
    {
        pressed &= (uint16_t)~mask;
        return;
    }
    if ((strcmp(event, "d") != 0) && (strcmp(event, "down") != 0))
    {
        return;
    }
    if (((pressed & mask) != 0U) && ((now - key_down_ms[key]) < HC04_KEY_REARM_MS))
    {
        return;
    }
    pressed |= mask;
    key_down_ms[key] = now;
    last_key         = key;
    display_ms       = now - HC04_DISPLAY_MS;
    switch (key)
    {
        case 1U:
            selected = HC04_SKY_DM;
            break;
        case 2U:
            selected = HC04_GROUND_DM;
            break;
        case 5U:
            hc04_toggle_enable(&dm_profiles[HC04_SKY_DM], true);
            break;
        case 6U:
            hc04_toggle_enable(&dm_profiles[HC04_GROUND_DM], false);
            break;
        case 7U:
            hc04_toggle_motion(&dm_profiles[HC04_GROUND_DM]);
            break;
        case 8U:
            hc04_toggle_motion(&dm_profiles[HC04_SKY_DM]);
            break;
        case 9U:
            if (m3508.motor == NULL)
            {
                status = "M3508 NOT CONFIGURED";
                break;
            }
            lift_requested = true;
            status         = "LIFT LEVEL 3";
            break;
        default:
            break;
    }
}

static void hc04_slider(uint8_t slider, float value)
{
    if ((selected != HC04_SKY_DM) || (value < 0.0f) || (value > 100.0f))
    {
        return;
    }

    Hc04_Dm_t *dm     = &dm_profiles[selected];
    const float scale = value / 100.0f;
    switch (slider)
    {
        case 1U:
            dm->kp = scale * dm->kp_max;
            break;
        case 2U:
            dm->kd = fmaxf(HC04_KD_MIN, scale * HC04_KD_MAX);
            break;
        case 3U:
            sky_dm_set_speed_limit(HC04_SKY_SPEED_MIN_RAD_S +
                                   scale * (HC04_SKY_SPEED_MAX_RAD_S - HC04_SKY_SPEED_MIN_RAD_S));
            return;
        default:
            return;
    }
    sky_dm_set_mit_gains(dm->kp, dm->kd);
}

static bool hc04_field_is(const char *field, const char *lowercase)
{
    while ((*field != '\0') && (tolower((unsigned char)*field) == *lowercase))
    {
        field++;
        lowercase++;
    }
    return (*field == '\0') && (*lowercase == '\0');
}

static void hc04_parse(uint32_t now)
{
    char *index = strchr(packet, ',');
    if (index == NULL)
    {
        return;
    }
    *index++    = '\0';
    char *value = strchr(index, ',');
    if (value == NULL)
    {
        return;
    }
    *value++       = '\0';
    bool is_key    = hc04_field_is(packet, "key") || hc04_field_is(packet, "k");
    bool is_slider = hc04_field_is(packet, "slider") || hc04_field_is(packet, "s");
    char *end;
    if (is_key)
    {
        if ((*index == 'k') || (*index == 'K'))
        {
            index++;
        }
        long id = strtol(index, &end, 10);
        if ((end == index) || (*end != '\0') || (id < 1L) || (id > 9L))
        {
            return;
        }
        if (hc04_field_is(value, "down") || hc04_field_is(value, "d"))
        {
            hc04_key((uint8_t)id, "d", now);
        }
        else if (hc04_field_is(value, "up") || hc04_field_is(value, "u"))
        {
            hc04_key((uint8_t)id, "u", now);
        }
    }
    else if (is_slider)
    {
        long id;
        if (hc04_field_is(index, "kp"))
        {
            id = 1L;
        }
        else if (hc04_field_is(index, "ki"))
        {
            id = 2L;
        }
        /* 旧版小程序第三个滑块仍用 kd 发报文，按物理滑块编号处理。 */
        else if (hc04_field_is(index, "kd") || hc04_field_is(index, "speed"))
        {
            id = 3L;
        }
        else
        {
            id = strtol(index, &end, 10);
            if ((end == index) || (*end != '\0') || (id < 1L) || (id > 3L))
            {
                return;
            }
        }
        float setting = strtof(value, &end);
        if ((end != value) && (*end == '\0') && isfinite(setting))
        {
            hc04_slider((uint8_t)id, setting);
        }
    }
}

static void hc04_finish_text_key(uint32_t now)
{
    if (!text_invalid && (text_key != '\0'))
    {
        hc04_key((uint8_t)(text_key - '0'), "d", now);
    }
    text_key     = '\0';
    text_invalid = false;
}

static void hc04_receive(uint32_t now)
{
    for (uint16_t i = 0U; i < 96U; i++)
    {
        uint32_t mask = __get_PRIMASK();
        __disable_irq();
        if (rx_error)
        {
            rx_read  = rx_write;
            rx_error = false;
            __set_PRIMASK(mask);
            packet_open  = false;
            text_key     = '\0';
            text_invalid = false;
            if (lift_requested)
            {
                second_lift_stop();
                lift_requested = false;
            }
            pressed = 0U;
            status  = "UART ERROR";
            return;
        }
        if (rx_read == rx_write)
        {
            __set_PRIMASK(mask);
            if (!packet_open && (now - text_rx_ms >= HC04_TEXT_KEY_IDLE_MS))
            {
                hc04_finish_text_key(now);
            }
            return;
        }
        char byte = (char)rx[rx_read];
        rx_read   = (uint16_t)((rx_read + 1U) % HC04_RX_SIZE);
        __set_PRIMASK(mask);

        if (byte == '[')
        {
            text_key       = '\0';
            text_invalid   = false;
            packet_open    = true;
            packet_invalid = false;
            packet_size    = 0U;
        }
        else if (packet_open && (byte == ']'))
        {
            packet[packet_size] = '\0';
            packet_open         = false;
            if (!packet_invalid)
            {
                hc04_parse(now);
            }
        }
        else if (packet_open)
        {
            if ((packet_size + 1U >= sizeof(packet)) || (byte < ' ') || (byte > '~'))
            {
                packet_invalid = true;
            }
            else if (!packet_invalid)
            {
                packet[packet_size++] = byte;
            }
        }
        else if ((byte == '\r') || (byte == '\n'))
        {
            hc04_finish_text_key(now);
        }
        else
        {
            text_rx_ms = now;
            if ((text_key == '\0') && (byte >= '1') && (byte <= '9'))
            {
                text_key = byte;
            }
            else
            {
                text_invalid = true;
            }
        }
    }
}

static BSP_CAN_Status_e hc04_send_neutral(const Hc04_Dm_t *dm)
{
    return CAN_Motor_DM_MIT(dm->bus, dm->id, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
}

static void hc04_prepare_dm(Hc04_Dm_t *dm, uint32_t now)
{
    if (!dm->mode_sent)
    {
        const BSP_CAN_Status_e result = DM_Set_Mode(dm->bus, dm->id, DM_Mode_MIT);
        if (result == BSP_CAN_OK)
        {
            dm->mode_sent = true;
            dm->state_ms  = now;
        }
        else if (result != BSP_CAN_BUSY)
        {
            dm->state = HC04_DM_OFF;
            status    = "DM MODE ERROR";
        }
        return;
    }
    if (now - dm->state_ms < HC04_MODE_DELAY_MS)
    {
        return;
    }

    const BSP_CAN_Status_e result = DM_Start(dm->bus, DM_Mode_MIT, dm->id);
    if (result == BSP_CAN_OK)
    {
        dm->state = HC04_DM_WAIT_POSITION;
    }
    else if (result != BSP_CAN_BUSY)
    {
        dm->state = HC04_DM_OFF;
        status    = "DM START ERROR";
    }
}

static BSP_CAN_Status_e hc04_run_ground(Hc04_Dm_t *dm, const DM_Motor_msg *feedback, uint32_t now)
{
    const float closed     = (GROUND_DIR > 0) ? GROUND_MAX : GROUND_MIN;
    const float target     = dm->moving ? (dm->forward ? closed : GROUND_ZERO) : dm->hold_rad;
    const uint32_t elapsed = now - dm->command_ms;
    dm->command_ms         = now;
    return ground_dm_step(dm->bus, dm->id, feedback, target, GROUND_MAX_SPEED, elapsed, &dm->reference_rad);
}

static void hc04_run_dm(Hc04_Dm_t *dm, bool sky, uint32_t now)
{
    if (dm->state == HC04_DM_OFF)
    {
        return;
    }
    if (dm->state == HC04_DM_STOPPING)
    {
        if (DM_Stop(dm->bus, DM_Mode_MIT, dm->id) == BSP_CAN_OK)
        {
            dm->state = HC04_DM_OFF;
        }
        return;
    }
    if (dm->state == HC04_DM_PREPARE)
    {
        hc04_prepare_dm(dm, now);
        return;
    }

    DM_Motor_msg feedback;
    const bool has_feedback = hc04_read_dm(dm, &feedback);
    if (!has_feedback && !dm->feedback_id_requested)
    {
        /* 模式写入未带回反馈 ID 时，另读一次 MST_ID。使能帧已经发出。 */
        const BSP_CAN_Status_e result = CAN_Motor_DM_Read_Reg(dm->bus, dm->id, DM_REG_MST_ID);
        dm->feedback_id_requested     = (result != BSP_CAN_BUSY);
    }
    if (!has_feedback || !isfinite(feedback.position_rad) || (feedback.ERR > 1U))
    {
        dm->state = HC04_DM_WAIT_POSITION;
        if (has_feedback && (feedback.ERR > 1U))
        {
            status = "DM ERROR";
        }
        (void)hc04_send_neutral(dm);
        return;
    }
    if (dm->state == HC04_DM_WAIT_POSITION)
    {
        dm->reference_rad = feedback.position_rad;
        dm->hold_rad      = feedback.position_rad;
        dm->command_ms    = now;
        dm->state         = HC04_DM_RUNNING;
        if (dm->moving)
        {
            hc04_start_motion(dm, feedback.ERR == 0U);
        }
        else
        {
            status = "DM READY";
        }
    }

    if (sky)
    {
        sky_dm_update_position(feedback.position_rad);
        if (!dm->moving)
        {
            sky_dm_hold_position();
        }
        else if (dm->forward)
        {
            dm_trun();
        }
        else
        {
            dm_turnback();
        }
        dm->reference_rad = sky_dm_reference_rad();
        return;
    }

    const BSP_CAN_Status_e result = hc04_run_ground(dm, &feedback, now);
    if ((result != BSP_CAN_OK) && (result != BSP_CAN_BUSY))
    {
        status = "DM SEND ERROR";
    }
}

static void hc04_run_lift(uint32_t now)
{
    if (!lift_requested)
    {
        return;
    }
    if (!hc04_dji_has_feedback(&m3508, now))
    {
        second_lift_stop();
        lift_requested = false;
        status         = "M3508 NO FEEDBACK";
        return;
    }

    (void)second_lift_run(LIFT2_LEVEL_3, LIFT2_LEVEL_3_ECD);
}

static void hc04_display(uint32_t now)
{
    if ((now - display_ms < HC04_DISPLAY_MS) || ((USART3->CR1 & USART_CR1_TXEIE) != 0U))
    {
        return;
    }

    const Hc04_Dm_t *dm = &dm_profiles[selected];
    DM_Motor_msg feedback;
    const bool has_feedback = hc04_read_dm(dm, &feedback);
    const bool enabled      = (dm->state == HC04_DM_RUNNING) && has_feedback && (feedback.ERR == 1U);
    const float speed       = (selected == HC04_SKY_DM) ? sky_dm_get_speed_limit() : GROUND_MAX_SPEED;
    const int size          = snprintf(tx, sizeof(tx),
                                       "[d-c]\r\n[d,0,0,%s %s]\r\n[d,0,20,%s]\r\n"
                                                "[d,0,40,K%u RX%lu %s]\r\n[d,0,60,P%.2f D%.2f V%.2f]\r\n"
                                                "[d,0,80,PV %+.3f rad]\r\n[d,0,100,OUT %+.2f Nm]\r\n",
                                       dm->name, enabled ? "ON" : "OFF",
                              has_feedback ? "CAN RX OK" : "CAN NO RX",
                                       (unsigned int)last_key, (unsigned long)rx_bytes, status,
                                       (double)dm->kp, (double)dm->kd, (double)speed,
                              has_feedback ? (double)feedback.position_rad : 0.0,
                              has_feedback ? (double)feedback.torque_nm : 0.0);
    if (hc04_start_tx(size))
    {
        display_ms = now;
    }
}

static void hc04_plot(uint32_t now)
{
    if ((USART3->CR1 & USART_CR1_TXEIE) != 0U)
    {
        return;
    }
    if (plot_profile != selected)
    {
        if (hc04_start_tx(snprintf(tx, sizeof(tx), "[p-c]\r\n")))
        {
            plot_profile = selected;
            plot_ms      = now;
        }
        return;
    }
    if (now - plot_ms < HC04_PLOT_MS)
    {
        return;
    }

    const Hc04_Dm_t *dm = &dm_profiles[selected];
    DM_Motor_msg feedback;
    if ((dm->state != HC04_DM_RUNNING) || !isfinite(dm->reference_rad) || !hc04_read_dm(dm, &feedback))
    {
        return;
    }
    if (hc04_start_tx(snprintf(tx, sizeof(tx), "[p,%.3f,%.3f,%.3f]\r\n",
                               (double)dm->reference_rad, (double)feedback.position_rad,
                               (double)feedback.torque_nm)))
    {
        plot_ms = now;
    }
}

static void hc04_justfloat_plot(uint32_t now)
{
    if ((now - plot_ms < HC04_JUSTFLOAT_MS) || ((USART3->CR1 & USART_CR1_TXEIE) != 0U))
    {
        return;
    }

    const Hc04_Dm_t *dm = &dm_profiles[selected];
    DM_Motor_msg feedback;
    if ((dm->state != HC04_DM_RUNNING) || !isfinite(dm->reference_rad) || !hc04_read_dm(dm, &feedback))
    {
        return;
    }
    const float channels[] = {
        feedback.torque_nm,
        0.0f,  // 保留原测试前馈通道
        feedback.speed_rad_s,
        feedback.position_rad,
        dm->reference_rad - feedback.position_rad,
        dm->reference_rad
    };
    static const uint8_t tail[] = { 0x00U, 0x00U, 0x80U, 0x7FU };
    _Static_assert(sizeof(float) == 4U, "JustFloat requires float32");

    memcpy(tx, channels, sizeof(channels));
    memcpy(tx + sizeof(channels), tail, sizeof(tail));
    if (hc04_start_tx(sizeof(channels) + sizeof(tail)))
    {
        plot_ms = now;
    }
}

void hc04_run(void)
{
    if (!initialized)
    {
        return;
    }
    uint32_t now = BSP_GetTickMs();
    if (now - control_ms < HC04_PERIOD_MS)
    {
        return;
    }
    control_ms = now;
    hc04_read_dji(&m3508, now);
    hc04_receive(now);
    if (rx_needs_restart)
    {
        rx_needs_restart = false;
        if (BSP_UART_StartReceive(BSP_UART_DEBUG, hc04_uart_rx) != BSP_OK)
        {
            rx_needs_restart = true;
        }
    }

    hc04_run_dm(&dm_profiles[HC04_SKY_DM], true, now);
    hc04_run_dm(&dm_profiles[HC04_GROUND_DM], false, now);
    hc04_run_lift(now);
    if (HC04_TX_JUSTFLOAT)
    {
        hc04_justfloat_plot(now);
    }
    else
    {
        hc04_display(now);
        hc04_plot(now);
    }
}

#endif /* STM32F407xx */
