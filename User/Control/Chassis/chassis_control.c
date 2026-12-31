#include "chassis_control.h"

#include <stdbool.h>

#define HELM_DEAD_ZONE_RPM 20

static int16_t abs_i16(int16_t value)
{
    return (value >= 0) ? value : (int16_t)(-value);
}

/* ---------------- 舵轮底盘 ---------------- */
int16_t Min_ecd_distance(int16_t target_ecd, int16_t current_ecd, int16_t *wheel_speed)
{
    int32_t ecd_distance;

    if (wheel_speed == NULL)
    {
        return 0;
    }

    ecd_distance = (int32_t)target_ecd - current_ecd;

    /* 先处理编码器零点回绕，将目标与当前角度的差值限制在正负半圈以内 */
    while (ecd_distance > HELM_ECD_HALF_ROUND)
    {
        ecd_distance -= HELM_ECD_PER_ROUND;
    }
    while (ecd_distance < -HELM_ECD_HALF_ROUND)
    {
        ecd_distance += HELM_ECD_PER_ROUND;
    }

    /* 舵向旋转180度并反转轮速时运动方向不变，以此将舵向转动限制在正负90度以内 */
    if (ecd_distance > HELM_ECD_QUARTER_ROUND)
    {
        ecd_distance -= HELM_ECD_HALF_ROUND;
        *wheel_speed = -*wheel_speed;
    }
    else if (ecd_distance < -HELM_ECD_QUARTER_ROUND)
    {
        ecd_distance += HELM_ECD_HALF_ROUND;
        *wheel_speed = -*wheel_speed;
    }

    return (int16_t)ecd_distance;
}

void Helm_Control_3(int16_t *lf_speed, int16_t *lf_ecd,
                    int16_t *rf_speed, int16_t *rf_ecd,
                    int16_t *mb_speed, int16_t *mb_ecd,
                    int16_t vx_set, int16_t vy_set, int16_t vw_set)
{
    const bool at_rest = (abs_i16(vx_set) <= HELM_DEAD_ZONE_RPM) &&
                         (abs_i16(vy_set) <= HELM_DEAD_ZONE_RPM) &&
                         (abs_i16(vw_set) <= HELM_DEAD_ZONE_RPM);

    /* 轮向电机控制 */
    const int16_t lf_rpm = sqrt(pow(vx_set + vw_set * sin60, 2) + pow(vy_set - vw_set * cos60, 2));
    const int16_t rf_rpm = sqrt(pow(vx_set - vw_set * sin60, 2) + pow(vy_set - vw_set * cos60, 2));
    const int16_t mb_rpm = sqrt(pow(vx_set, 2) + pow(vy_set + vw_set, 2));

    if (at_rest)
    {
        *lf_speed = 0;
        *rf_speed = 0;
        *mb_speed = 0;
    }
    else
    {
        *lf_speed = lf_rpm;
        *rf_speed = rf_rpm;
        *mb_speed = mb_rpm;
    }

    /* 舵向电机控制 */
    const int16_t lf_target_ecd = qatan2(vy_set - vw_set * cos60, vx_set - vw_set * sin60) * 180 / PI * 4096 / 180;
    const int16_t rf_target_ecd = qatan2(vy_set - vw_set * cos60, vx_set + vw_set * sin60) * 180 / PI * 4096 / 180;
    const int16_t mb_target_ecd = qatan2(vy_set + vw_set, vx_set) * 180 / PI * 4096 / 180;

    if (at_rest)
    {
        *lf_ecd = Min_ecd_distance(HELM_LF_ZERO_ECD_3, *lf_ecd, lf_speed);
        *rf_ecd = Min_ecd_distance(HELM_RF_ZERO_ECD_3, *rf_ecd, rf_speed);
        *mb_ecd = Min_ecd_distance(HELM_MB_ZERO_ECD_3, *mb_ecd, mb_speed);
    }
    else
    {
        *lf_ecd = Min_ecd_distance(HELM_LF_DIRECTION_3 * lf_target_ecd + HELM_LF_ZERO_ECD_3, *lf_ecd, lf_speed);
        *rf_ecd = Min_ecd_distance(HELM_RF_DIRECTION_3 * rf_target_ecd + HELM_RF_ZERO_ECD_3, *rf_ecd, rf_speed);
        *mb_ecd = Min_ecd_distance(HELM_MB_DIRECTION_3 * mb_target_ecd + HELM_MB_ZERO_ECD_3, *mb_ecd, mb_speed);
    }
}

void Helm_Control_4(int16_t *lf_speed, int16_t *lf_ecd,
                    int16_t *rf_speed, int16_t *rf_ecd,
                    int16_t *lb_speed, int16_t *lb_ecd,
                    int16_t *rb_speed, int16_t *rb_ecd,
                    int16_t vx_set, int16_t vy_set, int16_t vw_set)
{
    const bool at_rest = (abs_i16(vx_set) <= HELM_DEAD_ZONE_RPM) &&
                         (abs_i16(vy_set) <= HELM_DEAD_ZONE_RPM) &&
                         (abs_i16(vw_set) <= HELM_DEAD_ZONE_RPM);

    /* 轮向电机控制 */
    const int16_t lf_rpm = sqrt(pow(vx_set + vw_set * THETA, 2) + pow(vy_set - vw_set * THETA, 2));
    const int16_t rf_rpm = -sqrt(pow(vx_set - vw_set * THETA, 2) + pow(vy_set - vw_set * THETA, 2));
    const int16_t lb_rpm = sqrt(pow(vx_set + vw_set * THETA, 2) + pow(vy_set + vw_set * THETA, 2));
    const int16_t rb_rpm = sqrt(pow(vx_set - vw_set * THETA, 2) + pow(vy_set + vw_set * THETA, 2));

    if (at_rest)
    {
        *lf_speed = 0;
        *rf_speed = 0;
        *lb_speed = 0;
        *rb_speed = 0;
    }
    else
    {
        *lf_speed = lf_rpm;
        *rf_speed = rf_rpm;
        *lb_speed = lb_rpm;
        *rb_speed = rb_rpm;
    }

    /* 舵向电机控制 */
    const int16_t lf_target_ecd = qatan2(vy_set - vw_set * THETA, vx_set + vw_set * THETA) * 180 / PI * 4096 / 180;
    const int16_t rf_target_ecd = qatan2(vy_set - vw_set * THETA, vx_set - vw_set * THETA) * 180 / PI * 4096 / 180;
    const int16_t lb_target_ecd = qatan2(vy_set + vw_set * THETA, vx_set + vw_set * THETA) * 180 / PI * 4096 / 180;
    const int16_t rb_target_ecd = qatan2(vy_set + vw_set * THETA, vx_set - vw_set * THETA) * 180 / PI * 4096 / 180;

    if (at_rest)
    {
        *lf_ecd = Min_ecd_distance(HELM_LF_ZERO_ECD_4, *lf_ecd, lf_speed);
        *rf_ecd = Min_ecd_distance(HELM_RF_ZERO_ECD_4, *rf_ecd, rf_speed);
        *lb_ecd = Min_ecd_distance(HELM_LB_ZERO_ECD_4, *lb_ecd, lb_speed);
        *rb_ecd = Min_ecd_distance(HELM_RB_ZERO_ECD_4, *rb_ecd, rb_speed);
    }
    else
    {
        *lf_ecd = Min_ecd_distance(HELM_LF_DIRECTION_4 * lf_target_ecd + HELM_LF_ZERO_ECD_4, *lf_ecd, lf_speed);
        *rf_ecd = Min_ecd_distance(HELM_RF_DIRECTION_4 * rf_target_ecd + HELM_RF_ZERO_ECD_4, *rf_ecd, rf_speed);
        *lb_ecd = Min_ecd_distance(HELM_LB_DIRECTION_4 * lb_target_ecd + HELM_LB_ZERO_ECD_4, *lb_ecd, lb_speed);
        *rb_ecd = Min_ecd_distance(HELM_RB_DIRECTION_4 * rb_target_ecd + HELM_RB_ZERO_ECD_4, *rb_ecd, rb_speed);
    }
}

/* ---------------- 麦轮底盘 ---------------- */
#define WHEEL_DEAD_ZONE_RPM 200

void Wheel_Control(int16_t vx, int16_t vy, int16_t vw,
                   int16_t *lf_speed, int16_t *rf_speed,
                   int16_t *rb_speed, int16_t *lb_speed)
{
    /* 左前、右前、右后、左后。右前和左后电机方向取反。 */
    int16_t speeds[] = {
        (int16_t)(vy + vx + vw), (int16_t)(-(vy - vx - vw)),
        (int16_t)(vy + vx - vw), (int16_t)(-(vy - vx + vw))
    };
    const size_t wheel_count = sizeof(speeds) / sizeof(speeds[0]);
    int32_t max_speed        = 0;

    for (size_t i = 0; i < wheel_count; i++)
    {
        const int32_t speed     = speeds[i];
        const int32_t magnitude = (speed < 0) ? -speed : speed;
        if (magnitude < WHEEL_DEAD_ZONE_RPM)
        {
            speeds[i] = 0;
        }
        else if (magnitude > max_speed)
        {
            max_speed = magnitude;
        }
    }

    /* 四轮等比例限速，保持轮速比例。 */
    if (max_speed > M3508_OUTPUT_MAX)
    {
        const float scale = (float)M3508_OUTPUT_MAX / max_speed;
        for (size_t i = 0; i < wheel_count; i++)
        {
            speeds[i] = (int16_t)(speeds[i] * scale);
        }
    }

    *lf_speed = speeds[0];
    *rf_speed = speeds[1];
    *rb_speed = speeds[2];
    *lb_speed = speeds[3];
}
