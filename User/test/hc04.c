/* F407 工装调参。CubeMX 初始化 CAN1/CAN2/USART3 后调用 hc04_init()，
 * 每 2 ms 调用 hc04_run()。调参期间由本模块独占被测电机的控制。
 * USART3 PB10=TX、PB11=RX，默认 9600 8N1，须与 BLE 串口模块一致。
 * 按键 1/2/3 选 M2006 速度/达妙速度/达妙位置。7 切换夹取与张开确认零点，
 * 5 使能达妙，8 切换转出和返回，9 触发天空翻转。
 * 按键 4 留空。按键配置为非自锁并发送按下和松开，松开用于复位；只发按下时
 * 同一按键超过 HC04_KEY_REARM_MS 后可再次触发，期间重复按下按边沿去重。
 * 小程序可连续发送 [k,2,d][k,2,u]，也可将两个报文分别发送。
 * 按下发送设为文本时，也支持单独发送 ASCII 数字 1~9。
 * PID 滑块设 0~100。DJI 的三项为 Kp/Ki/Kd。
 * 达妙滑块 1/2 写 Kp/Ki，速度环的滑块 3 直接输入输出轴限速（rad/s）。
 * 小程序绘图随选参切换，用 [p] 发送目标和反馈，用 [p-c] 清除上一组曲线。
 * HC04_TX_JUSTFLOAT=1 时，串口改发达妙 JustFloat 曲线，接收指令格式相同。
 * 调参只改 RAM。绑定接口在 hc04_init() 前调用，ID 0 表示跳过。
 */

#if defined(STM32F407xx)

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
#include "usart.h"

#ifndef HC04_BAUD
#define HC04_BAUD                 9600U
#endif

#ifndef HC04_TX_JUSTFLOAT
#define HC04_TX_JUSTFLOAT         0
#endif

#define HC04_PERIOD_MS            2U
#define HC04_FEEDBACK_MS          100U
#define HC04_IDLE_SEND_MS         20U
#define HC04_DISPLAY_MS           350U
#define HC04_PLOT_MS              60U        // 9600 波特率下与显示数据共用 USART3
#define HC04_JUSTFLOAT_MS         50U        // 6 路，每帧 28 字节
#define HC04_KEY_REARM_MS         100U       // 只发按下时，同一按键再次触发的最小间隔
#define HC04_TEXT_KEY_IDLE_MS     20U        // 无换行的纯文本按键以串口空闲分隔
#define HC04_RX_SIZE              256U
#define HC04_DM_PMAX_RAD          12.50f      // 达妙反馈的默认位置量程
#define HC04_DM_SPEED_MIN_RAD_S   0.05f       // 滑块 3 的正限速范围
#define HC04_DM_SPEED_MAX_RAD_S   20.0f
#define HC04_DM_REG_SPEED_KP      0x19U
#define HC04_DM_REG_POSITION_KP   0x1BU
#define HC04_DM_REG_POSITION      0x50U

#ifndef HC04_DM_VMAX_RAD_S
#define HC04_DM_VMAX_RAD_S         30.0f      // 当前 DM-J4310-2EC V1.1 的默认 VMAX
#endif
#ifndef HC04_DM_TMAX_NM
#define HC04_DM_TMAX_NM            28.0f      // VOFA+ 试车时读取的 TMAX
#endif
#ifndef HC04_DM_OUTPUT_NM_PER_A
#define HC04_DM_OUTPUT_NM_PER_A     3.6f      // DM-J4340P-2EC 额定点 9 N*m / 2.5 A，仅供估算
#endif

typedef enum
{
    HC04_DM_OFF,
    HC04_DM_WAIT_PROTECTION,
    HC04_DM_READ_POSITION,
    HC04_DM_WAIT_ENABLE,
    HC04_DM_ENABLED,
    HC04_DM_STOPPING
} Hc04_DmState_e;

typedef enum
{
    HC04_2006_SPEED,
    HC04_DM_SPEED,
    HC04_DM_POSITION,
    HC04_3508_POSITION,
    HC04_PROFILE_COUNT
} Hc04_Profile_e;

typedef enum
{
    HC04_CLAW_IDLE,
    HC04_CLAW_GRIP,
    HC04_CLAW_CONFIRM_ZERO
} Hc04_Claw_e;

typedef struct
{
    const char *name;
    const char *unit;
    float kp;
    float ki;
    float kd;
    float kp_max;
    float ki_max;
    float kd_max;
} Hc04_Tune_t;

typedef struct
{
    DJI_Motor_t *motor;
    uint32_t frames;
    uint32_t rx_ms;
    int32_t ecd;
    int16_t rpm;
    int16_t current;
} Hc04_Dji_t;

static Hc04_Tune_t tunes[] = {
    {"M2006 SPEED", "rpm", 5.0f, 0.5f, 0.0f, 20.0f, 2.0f, 2.0f},
    {"DM SPEED",    "rad/s", 0.0f, 0.0f, 0.0f,  2.0f, 0.1f, 0.0f},
    {"DM POSITION", "rad", 0.0f, 0.0f, 0.0f,  4.0f, 0.1f, 0.0f},
    {"M3508 POS",   "deg", 0.2f, 0.0f, 0.0f,  1.0f, 0.1f, 0.5f}
};
static Hc04_Dji_t m2006 = {.motor = &motor_2006.ID2};
static Hc04_Dji_t m3508;
static uint8_t flip_id = 1U;
static bool flip_active;
static Hc04_Claw_e claw_action;
static uint8_t claw_gains_set;
static BSP_CAN_Bus_e dm_bus = BSP_CAN_BUS_2;
static uint32_t dm_id = 2U;
static Hc04_DmState_e dm_state;
static bool dm_configured;
static bool dm_turn_active;
static bool dm_forward;
static bool dm_speed_out_of_range;

typedef struct
{
    uint32_t tick;
    uint16_t position;
    uint16_t speed;
    uint16_t torque;
    uint8_t state;
    bool received;
} Hc04_DmFeedback_t;

static volatile Hc04_DmFeedback_t dm_rx;
static volatile bool dm_protection_ready;
static volatile bool dm_position_ready;
static volatile float dm_position;
static uint32_t dm_enable_ms;
static uint32_t dm_send_ms;
static float dm_hold_rad;
static uint8_t dm_gains_set[2];
static uint8_t dm_gains_pending[2];

static bool initialized;
static Hc04_Profile_e selected = HC04_2006_SPEED;
static Hc04_Profile_e dm_selected = HC04_DM_POSITION;
static uint16_t pressed;
static uint32_t key_down_ms[10];
static uint8_t last_key;
static uint32_t control_ms;
static uint32_t display_ms;
static uint32_t plot_ms;
static Hc04_Profile_e plot_profile = HC04_PROFILE_COUNT;
static const char *status = "READY";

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

/* 仅在 hc04_init 前绑定。达妙使用 CAN ID 的低 4 位识别反馈。 */
BSP_Status hc04_set_dm(BSP_CAN_Bus_e bus, uint32_t id)
{
    if (initialized)
    {
        return BSP_BUSY;
    }
    if (((bus != BSP_CAN_BUS_1) && (bus != BSP_CAN_BUS_2)) ||
        (id > 0x0FU))
    {
        return BSP_INVALID_ARGUMENT;
    }
    dm_bus = bus;
    dm_id = id;
    return BSP_OK;
}

BSP_Status hc04_set_m3508(BSP_CAN_Bus_e bus, uint8_t id)
{
    if (initialized)
    {
        return BSP_BUSY;
    }
    if ((bus != SKY_ARM_M3508_CAN) || (id > 8U) || (id == SKY_ID))
    {
        return BSP_INVALID_ARGUMENT;
    }
    flip_id = id;
    return BSP_OK;
}

static void hc04_dm_feedback(BSP_CAN_Bus_e bus, const BSP_CAN_Frame_t *frame)
{
    const uint8_t *data = frame->data;
    if ((bus != dm_bus) || (frame->id != DMReturn_ID) || (frame->length != 8U) ||
        ((data[0] & 0x0FU) != dm_id))
    {
        return;
    }
    /* 寄存器应答与周期反馈共用 MST_ID。 */
    if ((data[0] == dm_id) && (data[1] == 0U) &&
        ((data[2] == 0x33U) || (data[2] == 0x55U)))
    {
        if ((data[2] == 0x33U) && (data[3] == HC04_DM_REG_POSITION))
        {
            float position;
            memcpy(&position, &data[4], sizeof(position));
            dm_position = position;
            dm_position_ready = true;
        }
        else if ((data[2] == 0x55U) && (data[3] == DM_REG_OC_VALUE))
        {
            const float expected = SKY_ARM_DM_OC_RATIO;
            dm_protection_ready = (memcmp(&data[4], &expected, sizeof(expected)) == 0);
        }
        return;
    }
    dm_rx.tick = BSP_GetTickMs();
    dm_rx.position = (uint16_t)((uint16_t)data[1] << 8) | data[2];
    dm_rx.speed = (uint16_t)((uint16_t)data[3] << 4) | (data[4] >> 4);
    dm_rx.torque = (uint16_t)((uint16_t)(data[4] & 0x0FU) << 8) | data[5];
    dm_rx.state = data[0] >> 4;
    dm_rx.received = true;
}

static bool hc04_read_dm(Hc04_DmFeedback_t *feedback)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    *feedback = dm_rx;
    __set_PRIMASK(mask);
    return feedback->received && (BSP_GetTickMs() - feedback->tick < HC04_FEEDBACK_MS);
}

static float hc04_dm_position_rad(const Hc04_DmFeedback_t *feedback)
{
    return (float)feedback->position * (2.0f * HC04_DM_PMAX_RAD / 65535.0f) - HC04_DM_PMAX_RAD;
}

static float hc04_dm_speed_rad_s(const Hc04_DmFeedback_t *feedback)
{
    return (float)feedback->speed * (2.0f * HC04_DM_VMAX_RAD_S / 4095.0f) - HC04_DM_VMAX_RAD_S;
}

static float hc04_dm_speed_ref_rad_s(float position_error)
{
    if (dm_turn_active && (fabsf(position_error) > SKY_ARM_DM_DEADBAND_RAD))
    {
        return copysignf(sky_dm_get_speed_limit(), position_error);
    }
    return 0.0f;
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

/* 现有位置速度发送接口不返回状态，使能前需要确认保持帧已入队。 */
static BSP_CAN_Status_e hc04_dm_send_position(float position_rad)
{
    BSP_CAN_Frame_t frame = {.id = 0x100U + dm_id, .length = 8U};
    const float speed_limit = SKY_ARM_DM_MAX_RAD_S;
    memcpy(&frame.data[0], &position_rad, sizeof(position_rad));
    memcpy(&frame.data[4], &speed_limit, sizeof(speed_limit));
    return BSP_CAN_Send(dm_bus, &frame);
}

static void hc04_uart_rx(const uint8_t *data, uint16_t length)
{
    if (data == NULL)
    {
        rx_error = true;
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
        rx_write = next;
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
    DJI_Motor_Init();
    if ((dm_id != 0U) && (BSP_CAN_RegisterRxCallback(dm_bus, hc04_dm_feedback) != BSP_CAN_OK))
    {
        return BSP_ERROR;
    }
    if ((BSP_CAN_Start(BSP_CAN_BUS_1) != BSP_CAN_OK) || (BSP_CAN_Start(BSP_CAN_BUS_2) != BSP_CAN_OK))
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

    sky_grip_init();
    if (sky_flip_init(flip_id, 1))
    {
        DJI_Motor_t *const motors[] = {
            &motor_3508.ID1, &motor_3508.ID2, &motor_3508.ID3, &motor_3508.ID4,
            &motor_3508.ID5, &motor_3508.ID6, &motor_3508.ID7, &motor_3508.ID8
        };
        m3508.motor = motors[flip_id - 1U];
    }
    sky_dm_bind_enabled(dm_bus, 0U);
    if (dm_id != 0U)
    {
        dm_configured = (DM_Set_Mode(dm_bus, dm_id, DM_Mode_Pos_Speed) == BSP_CAN_OK);
        BSP_DelayMs(5U);
        dm_state = HC04_DM_STOPPING;
    }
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
    dji->ecd = dji->motor->total_ecd;
    dji->rpm = dji->motor->speed;
    dji->current = dji->motor->current;
    __set_PRIMASK(mask);
    if (frames != dji->frames)
    {
        dji->frames = frames;
        dji->rx_ms = now;
    }
}

static void hc04_apply_dji_gains(PID_t *pid, Hc04_Profile_e profile, uint8_t set)
{
    const Hc04_Tune_t *tune = &tunes[profile];
    if ((set & 1U) != 0U)
    {
        pid->kp = tune->kp;
    }
    if ((set & 2U) != 0U)
    {
        pid->ki = tune->ki;
    }
    if ((set & 4U) != 0U)
    {
        pid->kd = tune->kd;
    }
}

static void hc04_run_claw(void)
{
    /* 只覆盖已调过的速度环增益。限流和夹取判断由天空夹爪处理。 */
    if ((sky_grip_state == SKY_GRIP_OPENING) || (sky_grip_state == SKY_GRIP_HOMING) ||
        (sky_grip_state == SKY_GRIP_HOLDING))
    {
        hc04_apply_dji_gains(m2006.motor->speed_pid, HC04_2006_SPEED, claw_gains_set);
    }

    if (claw_action == HC04_CLAW_GRIP)
    {
        (void)sky_home();
    }
    else if (claw_action == HC04_CLAW_CONFIRM_ZERO)
    {
        (void)sky_grip_confirm_zero();
    }
}

static void hc04_enable_dm(uint32_t now)
{
    if (dm_state == HC04_DM_ENABLED)
    {
        return;
    }
    if (!dm_configured || (dm_state != HC04_DM_OFF))
    {
        status = "DM NOT READY";
        return;
    }

    dm_protection_ready = false;
    if (sky_dm_write_overcurrent(dm_bus, dm_id) != BSP_CAN_OK)
    {
        status = "DM OC SEND ERROR";
        return;
    }
    dm_enable_ms = now;
    dm_state = HC04_DM_WAIT_PROTECTION;
    status = "DM WAIT OC CONFIRM";
}

static BSP_CAN_Status_e hc04_request_dm_position(void)
{
    /* 使用位置寄存器的完整精度设置初次保持目标。 */
    const BSP_CAN_Frame_t request = {
        .id = 0x7FFU, .length = 8U, .data = {(uint8_t)dm_id, 0U, 0x33U, HC04_DM_REG_POSITION}
    };
    dm_position_ready = false;
    return BSP_CAN_Send(dm_bus, &request);
}

static void hc04_toggle_dm(void)
{
    selected = dm_selected;
    if (dm_state != HC04_DM_ENABLED)
    {
        status = "DM PRESS KEY 5";
        return;
    }
    dm_forward = !dm_forward;
    dm_turn_active = true;
    status = dm_forward ? "DM TURN" : "DM TURN BACK";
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
    last_key = key;
    display_ms = now - HC04_DISPLAY_MS;
    if (key == 7U)
    {
        selected = HC04_2006_SPEED;
        if (claw_action == HC04_CLAW_GRIP)
        {
            sky_grip_init();
            claw_action = HC04_CLAW_CONFIRM_ZERO;
            status = "CLAW ZERO";
        }
        else
        {
            claw_action = HC04_CLAW_GRIP;
            status = "CLAW GRIP";
        }
    }
    else if (key == 8U)
    {
        hc04_toggle_dm();
    }
    else if (key == 9U)
    {
        selected = HC04_3508_POSITION;
        flip_active = (m3508.motor != NULL);
        status = flip_active ? "M3508 FLIP" : "M3508 NOT CONFIGURED";
    }
    else if (key == 5U)
    {
        hc04_enable_dm(now);
    }
    else if ((key >= 1U) && (key <= 3U))
    {
        selected = (Hc04_Profile_e)(key - 1U);
        if (key != 1U)
        {
            dm_selected = selected;
        }
    }
}

static void hc04_slider(uint8_t slider, float value)
{
    bool is_dm = (selected == HC04_DM_SPEED) || (selected == HC04_DM_POSITION);
    if (is_dm && (slider == 3U))
    {
        if (selected == HC04_DM_SPEED)
        {
            dm_speed_out_of_range = (value < HC04_DM_SPEED_MIN_RAD_S) || (value > HC04_DM_SPEED_MAX_RAD_S);
            if (!dm_speed_out_of_range)
            {
                sky_dm_set_speed_limit(value);
            }
        }
        return;
    }
    if ((value < 0.0f) || (value > 100.0f))
    {
        return;
    }
    Hc04_Tune_t *p = &tunes[selected];
    const float scale = value / 100.0f;
    switch (slider)
    {
        case 1U: p->kp = scale * p->kp_max; break;
        case 2U: p->ki = scale * p->ki_max; break;
        case 3U: p->kd = scale * p->kd_max; break;
        default: return;
    }
    uint8_t bit = (uint8_t)(1U << (slider - 1U));
    if (is_dm)
    {
        dm_gains_pending[selected - HC04_DM_SPEED] |= bit;
    }
    else if (selected == HC04_2006_SPEED)
    {
        claw_gains_set |= bit;
    }
    else if (m3508.motor != NULL)
    {
        hc04_apply_dji_gains(m3508.motor->angle_pid, HC04_3508_POSITION, bit);
    }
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
    *index++ = '\0';
    char *value = strchr(index, ',');
    if (value == NULL)
    {
        return;
    }
    *value++ = '\0';
    bool is_key = hc04_field_is(packet, "key") || hc04_field_is(packet, "k");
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
        else if (hc04_field_is(index, "kd"))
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
    text_key = '\0';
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
            rx_read = rx_write;
            rx_error = false;
            __set_PRIMASK(mask);
            packet_open = false;
            text_key = '\0';
            text_invalid = false;
            sky_grip_init();
            claw_action = HC04_CLAW_IDLE;
            if (flip_active)
            {
                CAN2_Send_DJI_Motor(m3508.motor, ZERO_OUTPUT);
                flip_active = false;
            }
            dm_turn_active = false;
            dm_forward = false;
            sky_dm_bind_enabled(dm_bus, 0U);
            if (dm_state != HC04_DM_OFF)
            {
                dm_state = HC04_DM_STOPPING;
            }
            pressed = 0U;
            status = "UART ERROR";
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
        rx_read = (uint16_t)((rx_read + 1U) % HC04_RX_SIZE);
        __set_PRIMASK(mask);

        if (byte == '[')
        {
            text_key = '\0';
            text_invalid = false;
            packet_open = true;
            packet_invalid = false;
            packet_size = 0U;
        }
        else if (packet_open && (byte == ']'))
        {
            packet[packet_size] = '\0';
            packet_open = false;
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

static void hc04_write_dm_gains(void)
{
    if (!dm_configured || ((dm_state != HC04_DM_OFF) && (dm_state != HC04_DM_ENABLED)))
    {
        return;
    }
    for (uint8_t loop = 0U; loop < 2U; loop++)
    {
        uint8_t pending = dm_gains_pending[loop];
        if (pending == 0U)
        {
            continue;
        }
        const Hc04_Tune_t *p = &tunes[HC04_DM_SPEED + loop];
        uint8_t gain = ((pending & 1U) != 0U) ? 0U : 1U;
        uint8_t reg = (loop == 0U) ? HC04_DM_REG_SPEED_KP : HC04_DM_REG_POSITION_KP;
        const float value = (gain == 0U) ? p->kp : p->ki;
        uint32_t bits;
        memcpy(&bits, &value, sizeof(bits));
        if (CAN_Motor_DM_Write_Reg(dm_bus, dm_id, reg + gain, bits) == BSP_CAN_OK)
        {
            uint8_t mask = (uint8_t)(1U << gain);
            dm_gains_set[loop] |= mask;
            dm_gains_pending[loop] &= (uint8_t)~mask;
        }
        return;
    }
}

static void hc04_stop_dm(const char *reason)
{
    dm_turn_active = false;
    dm_forward = false;
    sky_dm_bind_enabled(dm_bus, 0U);
    dm_state = HC04_DM_STOPPING;
    status = reason;
}

static void hc04_run_dm(uint32_t now)
{
    if (dm_state == HC04_DM_OFF)
    {
        return;
    }
    if (dm_state == HC04_DM_STOPPING)
    {
        if (DM_Stop(dm_bus, DM_Mode_Pos_Speed, dm_id) == BSP_CAN_OK)
        {
            dm_state = HC04_DM_OFF;
        }
        return;
    }
    if ((dm_state != HC04_DM_ENABLED) && (now - dm_enable_ms >= HC04_FEEDBACK_MS))
    {
        hc04_stop_dm((dm_state == HC04_DM_WAIT_PROTECTION) ? "DM OC NO CONFIRM" : "DM NO ENABLE RX");
        return;
    }
    if (dm_state == HC04_DM_WAIT_PROTECTION)
    {
        if (!dm_protection_ready)
        {
            return;
        }
        BSP_CAN_Status_e result = hc04_request_dm_position();
        if (result == BSP_CAN_OK)
        {
            dm_enable_ms = now;
            dm_state = HC04_DM_READ_POSITION;
            status = "DM WAIT ENABLE";
        }
        else if (result != BSP_CAN_BUSY)
        {
            hc04_stop_dm("DM SEND ERROR");
        }
        return;
    }
    if (dm_state == HC04_DM_READ_POSITION)
    {
        if (!dm_position_ready)
        {
            return;
        }
        dm_hold_rad = dm_position;
        if (!isfinite(dm_hold_rad) || (fabsf(dm_hold_rad) > HC04_DM_PMAX_RAD))
        {
            hc04_stop_dm("DM POSITION RANGE");
            return;
        }
        dm_rx.received = false;
        if ((hc04_dm_send_position(dm_hold_rad) != BSP_CAN_OK) ||
            (DM_Start(dm_bus, DM_Mode_Pos_Speed, dm_id) != BSP_CAN_OK))
        {
            hc04_stop_dm("DM SEND ERROR");
            return;
        }
        dm_state = HC04_DM_WAIT_ENABLE;
        return;
    }

    Hc04_DmFeedback_t feedback;
    bool fresh = hc04_read_dm(&feedback);
    if ((dm_state == HC04_DM_WAIT_ENABLE) && fresh && (feedback.state == 1U))
    {
        sky_dm_bind_enabled(dm_bus, dm_id);
        dm_state = HC04_DM_ENABLED;
        status = "DM ENABLED";
    }
    if ((fresh && (feedback.state >= 8U)) ||
        ((dm_state == HC04_DM_ENABLED) && (!fresh || (feedback.state != 1U))))
    {
        hc04_stop_dm("DM FEEDBACK ERROR");
        return;
    }
    if (dm_turn_active)
    {
        sky_dm_update_position(hc04_dm_position_rad(&feedback));
        if (dm_forward)
        {
            dm_trun();
        }
        else
        {
            dm_turnback();
        }
    }
    else if (now - dm_send_ms >= HC04_IDLE_SEND_MS)
    {
        if (hc04_dm_send_position(dm_hold_rad) != BSP_CAN_OK)
        {
            hc04_stop_dm("DM SEND ERROR");
        }
        dm_send_ms = now;
    }
}

static void hc04_display(uint32_t now)
{
    if ((now - display_ms < HC04_DISPLAY_MS) || ((USART3->CR1 & USART_CR1_TXEIE) != 0U))
    {
        return;
    }

    const Hc04_Tune_t *p = &tunes[selected];
    float actual = 0.0f;
    float effort = 0.0f;
    const char *effort_unit = "raw";
    char gains[36];
    char speed_line[48] = "";
    bool has_feedback;
    snprintf(gains, sizeof(gains), "P%.2f I%.2f D%.2f", (double)p->kp, (double)p->ki, (double)p->kd);
    if (selected == HC04_2006_SPEED)
    {
        actual = (float)m2006.rpm / SKY_RATIO;
        effort = (float)m2006.current / 1000.0f;
        effort_unit = "A";
        has_feedback = hc04_dji_has_feedback(&m2006, now);
    }
    else if (selected == HC04_3508_POSITION)
    {
        actual = (float)m3508.ecd * 360.0f / (8192.0f * SKY_ARM_M3508_RATIO);
        effort = (float)m3508.current;
        has_feedback = hc04_dji_has_feedback(&m3508, now);
    }
    else
    {
        Hc04_DmFeedback_t feedback;
        has_feedback = hc04_read_dm(&feedback);
        uint8_t set = dm_gains_set[selected - HC04_DM_SPEED];
        char proportional[12] = "--";
        char integral[12] = "--";
        if ((set & 1U) != 0U)
        {
            snprintf(proportional, sizeof(proportional), "%.2f", (double)p->kp);
        }
        if ((set & 2U) != 0U)
        {
            snprintf(integral, sizeof(integral), "%.2f", (double)p->ki);
        }
        if (selected == HC04_DM_SPEED)
        {
            float limit_rad_s = fminf(sky_dm_get_speed_limit(), HC04_DM_SPEED_MAX_RAD_S);
            unsigned int limit = (unsigned int)(limit_rad_s * 100.0f + 0.5f);
            snprintf(gains, sizeof(gains), "P%s I%s", proportional, integral);
            snprintf(speed_line, sizeof(speed_line), "[d,0,120,Vlim %u.%02u rad/s%s]\r\n",
                     limit / 100U, limit % 100U, dm_speed_out_of_range ? " !RANGE" : "");
        }
        else
        {
            snprintf(gains, sizeof(gains), "P%s I%s D--", proportional, integral);
        }
        if (has_feedback)
        {
            actual = (selected == HC04_DM_SPEED) ? hc04_dm_speed_rad_s(&feedback) :
                     hc04_dm_position_rad(&feedback);
            effort = (float)feedback.torque;
        }
    }

    int size = snprintf(tx, sizeof(tx),
                        "[d-c]\r\n[d,0,0,%s]\r\n[d,0,20,%s %s]\r\n"
                        "[d,0,40,K%u RX%lu %s]\r\n"
                        "[d,0,60,%s]\r\n[d,0,80,PV %+.2f]\r\n"
                        "[d,0,100,OUT %+.2f %s]\r\n%s",
                        has_feedback ? "CAN RX OK" : "CAN NO RX", p->name, p->unit, (unsigned int)last_key,
                        (unsigned long)rx_bytes, status, gains,
                        (double)actual, (double)effort, effort_unit, speed_line);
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
            plot_ms = now;
        }
        return;
    }
    if (now - plot_ms < HC04_PLOT_MS)
    {
        return;
    }

    int size;
    if (selected == HC04_2006_SPEED)
    {
        if (!hc04_dji_has_feedback(&m2006, now))
        {
            return;
        }
        float target_rpm = (float)m2006.motor->target_speed / SKY_RATIO;
        size = snprintf(tx, sizeof(tx), "[p,%.2f,%.2f]\r\n", (double)target_rpm, (double)((float)m2006.rpm / SKY_RATIO));
    }
    else if (selected == HC04_3508_POSITION)
    {
        if (!flip_active || !hc04_dji_has_feedback(&m3508, now))
        {
            return;
        }
        const float deg_per_count = 360.0f / (8192.0f * SKY_ARM_M3508_RATIO);
        size = snprintf(tx, sizeof(tx), "[p,%.2f,%.2f]\r\n", (double)((float)m3508.motor->target_ecd * deg_per_count),
                        (double)((float)m3508.ecd * deg_per_count));
    }
    else
    {
        Hc04_DmFeedback_t feedback;
        if ((dm_state != HC04_DM_ENABLED) || !hc04_read_dm(&feedback))
        {
            return;
        }
        const float actual_rad = hc04_dm_position_rad(&feedback);
        const float target_rad = dm_turn_active ? sky_dm_target_rad(dm_forward) : dm_hold_rad;
        if (selected == HC04_DM_SPEED)
        {
            const float speed_ref = hc04_dm_speed_ref_rad_s(target_rad - actual_rad);
            size = snprintf(tx, sizeof(tx), "[p,%.3f,%.3f]\r\n", (double)speed_ref,
                            (double)hc04_dm_speed_rad_s(&feedback));
        }
        else
        {
            size = snprintf(tx, sizeof(tx), "[p,%.3f,%.3f]\r\n", (double)target_rad, (double)actual_rad);
        }
    }
    if (hc04_start_tx(size))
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

    Hc04_DmFeedback_t feedback;
    if ((dm_state != HC04_DM_ENABLED) || !hc04_read_dm(&feedback))
    {
        return;
    }

    const float torque_nm = (float)feedback.torque * (2.0f * HC04_DM_TMAX_NM / 4095.0f) - HC04_DM_TMAX_NM;
    const float actual_rad = hc04_dm_position_rad(&feedback);
    const float target_rad = dm_turn_active ? sky_dm_target_rad(dm_forward) : dm_hold_rad;
    const float channels[] = {
        torque_nm,
        torque_nm / HC04_DM_OUTPUT_NM_PER_A,
        hc04_dm_speed_rad_s(&feedback),
        actual_rad,
        hc04_dm_speed_ref_rad_s(target_rad - actual_rad),
        target_rad
    };
    static const uint8_t tail[] = {0x00U, 0x00U, 0x80U, 0x7FU};
    _Static_assert(sizeof(float) == 4U, "JustFloat requires float32");

    /* STM32F407 的 float32 按小端排列，直接写入串口缓冲。 */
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
    hc04_read_dji(&m2006, now);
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

    hc04_run_dm(now);
    hc04_run_claw();
    if (flip_active)
    {
        m3508_turn();
    }
    hc04_write_dm_gains();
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
