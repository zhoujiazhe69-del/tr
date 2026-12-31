#include "arm_linkage.h"

#include <math.h>
#include <stdint.h>

#include "Arm_control.h"
#include "bsp_suction.h"
#include "lift.h"

/* ---------------- 大地夹箱与放箱 ---------------- */
#define BOX_PLACE_TOLERANCE_RAD 0.2f   // 放箱高度允许误差，rad
#define BOX_STILL_SPAN_RAD      0.02f  // 停稳窗口内的角度变化范围，rad
#define BOX_STILL_FRAMES        8U     // 停稳所需的新反馈帧数
#define BOX_STILL_MS            70U    // 停稳窗口最短时间，ms

typedef enum
{
    ARM_BOX_PENDING,
    ARM_BOX_GRIPPED,
    ARM_BOX_EMPTY
} Arm_Box_Result_e;

typedef struct
{
    bool has_sample;
    bool has_moved;
    float start_angle;
    float min_angle;
    float max_angle;
    uint32_t last_rx_ms;
    uint32_t still_since_ms;
    uint32_t still_frames;
} Box_Grip_Samples_t;

static Arm_Box_State_e box_state;
static Box_Grip_Samples_t box_samples;

void arm_box_reset(void)
{
    box_state = ARM_BOX_IDLE;
}

bool arm_box_pick_start(void)
{
    if ((box_state != ARM_BOX_IDLE) &&
        (box_state != ARM_BOX_OPEN_EMPTY) &&
        (box_state != ARM_BOX_OPEN_PLACED))
    {
        return false;
    }
    box_state              = ARM_BOX_CLOSING;
    box_samples.has_sample = false;
    return true;
}

bool arm_box_place_start(void)
{
    if (box_state != ARM_BOX_LIFTING)
    {
        return false;
    }
    box_state = ARM_BOX_LOWERING;
    return true;
}

static bool arm_box_at_closed_end(float angle)
{
    const float target = (GROUND_DIR > 0) ? GROUND_MAX : GROUND_MIN;

    return angle * GROUND_DIR >= target * GROUND_DIR;
}

static Arm_Box_Result_e arm_box_grip_result(void)
{
    float angle;
    uint32_t rx_ms;

    if ((ground_grip_state == GROUND_GRIP_CLOSE_FAULT) || !ground_grip_position(&angle, &rx_ms))
    {
        box_samples.has_sample = false;
        return ARM_BOX_PENDING;
    }

    if (arm_box_at_closed_end(angle))
    {
        return ARM_BOX_EMPTY;
    }
    if (box_samples.has_sample && (rx_ms == box_samples.last_rx_ms))
    {
        return ARM_BOX_PENDING;
    }
    if (!box_samples.has_sample || (rx_ms - box_samples.last_rx_ms >= GROUND_FEEDBACK_MS))
    {
        box_samples.start_angle  = angle;
        box_samples.has_moved    = false;
        box_samples.still_frames = 0U;
    }
    box_samples.has_sample = true;
    box_samples.last_rx_ms = rx_ms;

    /* 先观察到向闭合方向运动，再判断是否提前停住。 */
    if ((angle - box_samples.start_angle) * GROUND_DIR > BOX_STILL_SPAN_RAD)
    {
        box_samples.has_moved = true;
    }
    if (!box_samples.has_moved)
    {
        return ARM_BOX_PENDING;
    }

    const float min_angle = fminf(box_samples.min_angle, angle);
    const float max_angle = fmaxf(box_samples.max_angle, angle);
    if ((box_samples.still_frames == 0U) || (max_angle - min_angle > BOX_STILL_SPAN_RAD))
    {
        box_samples.min_angle      = angle;
        box_samples.max_angle      = angle;
        box_samples.still_since_ms = rx_ms;
        box_samples.still_frames   = 1U;
    }
    else
    {
        box_samples.min_angle = min_angle;
        box_samples.max_angle = max_angle;
        box_samples.still_frames++;
    }
    if ((box_samples.still_frames >= BOX_STILL_FRAMES) && (rx_ms - box_samples.still_since_ms >= BOX_STILL_MS))
    {
        return ARM_BOX_GRIPPED;
    }
    return ARM_BOX_PENDING;
}

Arm_Box_State_e arm_box_run_with_lift_ready(bool lift_ready)
{
    if (box_state == ARM_BOX_CLOSING)
    {
        const Arm_Box_Result_e result = arm_box_grip_result();
        if (result == ARM_BOX_GRIPPED)
        {
            box_state = ARM_BOX_WAIT_LIFT;
        }
        else if (result == ARM_BOX_EMPTY)
        {
            box_state = ARM_BOX_OPEN_EMPTY;
        }
    }

    if (box_state == ARM_BOX_WAIT_LIFT)
    {
        float angle;
        uint32_t rx_ms;

        if (ground_grip_position(&angle, &rx_ms) &&
            (ground_grip_state != GROUND_GRIP_CLOSE_FAULT))
        {
            if (arm_box_at_closed_end(angle))
            {
                box_state = ARM_BOX_OPEN_EMPTY;
            }
            else if (lift_ready)
            {
                box_state = ARM_BOX_LIFTING;
            }
        }
    }

    if ((box_state == ARM_BOX_LOWERING) &&
        first_lift_at_target(LIFT1_MID_RAD, BOX_PLACE_TOLERANCE_RAD))
    {
        box_state = ARM_BOX_OPEN_PLACED;
    }

    switch (box_state)
    {
        case ARM_BOX_CLOSING:
        case ARM_BOX_WAIT_LIFT:
            ground_grip(GROUND_MAX_SPEED);
            break;
        case ARM_BOX_LIFTING:
        case ARM_BOX_LOWERING:
            ground_grip(GROUND_MAX_SPEED);
            first_lift((box_state == ARM_BOX_LIFTING) ? LIFT1_HIGH_RAD : LIFT1_MID_RAD);
            break;
        case ARM_BOX_OPEN_PLACED:
            first_lift(LIFT1_MID_RAD);
            ground_release();
            break;
        case ARM_BOX_OPEN_EMPTY:
            ground_release();
            break;
        default:
            break;
    }
    return box_state;
}

Arm_Box_State_e arm_box_run(void)
{
    return arm_box_run_with_lift_ready(true);
}

/* ---------------- 天空吸盘回位 ---------------- */
static bool sky_returning;

void arm_sky_suction_run(bool suction_on, bool secured)
{
    if (!suction_on)
    {
        (void)bsp_sky_suction_release();
        sky_returning = false;
        return;
    }
    if (bsp_sky_suction_grip() != BSP_OK)
    {
        return;
    }
    if (secured)
    {
        sky_returning = true;
    }
    if (sky_returning)
    {
        sky_flip_return();
    }
}
