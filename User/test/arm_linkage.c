#include "arm_linkage.h"

#include <math.h>
#include <stdint.h>

#include "Arm_control.h"
#include "bsp_suction.h"
#include "bsp_time.h"
#include "lift.h"

/* ---------------- 大地夹箱与放箱 ---------------- */
#define BOX_PLACE_TOLERANCE_RAD 0.2f     // 放箱高度允许误差，rad
#define BOX_EMPTY_RAD           (-1.5f)  // 夹空判定使用实测角度，rad
#define BOX_STILL_SPAN_RAD      0.02f    // 停稳窗口内的角度变化范围，rad
#define BOX_STILL_FRAMES        8U       // 停稳所需的新反馈帧数
#define BOX_STILL_MS            70U      // 停稳窗口最短时间，ms

typedef enum
{
    ARM_BOX_PENDING,
    ARM_BOX_GRIPPED,
    ARM_BOX_EMPTY
} Arm_Box_Result_e;

typedef struct
{
    bool has_sample;
    float min_angle;
    float max_angle;
    uint32_t last_rx_ms;
    uint32_t still_since_ms;
    uint32_t still_frames;
} Box_Grip_Samples_t;

static Arm_Box_State_e box_state;
static Box_Grip_Samples_t box_samples;
static float box_place_rad;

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

bool arm_box_place_start_at(float angle_rad)
{
    if (box_state != ARM_BOX_LIFTING)
    {
        return false;
    }
    box_place_rad = angle_rad;
    box_state     = ARM_BOX_LOWERING;
    return true;
}

bool arm_box_place_start(void)
{
    return arm_box_place_start_at(LIFT1_MID_RAD);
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

    if (angle <= BOX_EMPTY_RAD)
    {
        return ARM_BOX_EMPTY;
    }
    if ((angle - GROUND_ZERO) * GROUND_DIR <= BOX_STILL_SPAN_RAD)
    {
        box_samples.has_sample = false;
        return ARM_BOX_PENDING;
    }
    if (box_samples.has_sample && (rx_ms == box_samples.last_rx_ms))
    {
        return ARM_BOX_PENDING;
    }
    if (!box_samples.has_sample || (rx_ms - box_samples.last_rx_ms >= GROUND_FEEDBACK_MS))
    {
        box_samples.still_frames = 0U;
    }
    box_samples.has_sample = true;
    box_samples.last_rx_ms = rx_ms;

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

Arm_Box_State_e arm_box_run_with_lift_target(bool lift_ready, float lift_rad)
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
            if (angle <= BOX_EMPTY_RAD)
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
        first_lift_at_target(box_place_rad, BOX_PLACE_TOLERANCE_RAD))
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
            first_lift((box_state == ARM_BOX_LIFTING) ? lift_rad : box_place_rad);
            break;
        case ARM_BOX_OPEN_PLACED:
            first_lift(box_place_rad);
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

Arm_Box_State_e arm_box_run_with_lift_ready(bool lift_ready)
{
    return arm_box_run_with_lift_target(lift_ready, LIFT1_HIGH_RAD);
}

Arm_Box_State_e arm_box_run(void)
{
    return arm_box_run_with_lift_ready(true);
}

/* ---------------- 天空方块夹取联动 ---------------- */
#define SKY_RELEASE_HOLD_MS 2000U  // 夹爪张开到位后的停留时间，ms
#define SKY_DM_TOL_RAD      0.1f   // 水平和直立到位误差，rad

typedef struct
{
    Arm_Sky_State_e state;
    uint32_t opened_ms;
    int32_t pending_steps;
    bool suction_on;
} Sky_Pick_t;

static Sky_Pick_t sky;

void arm_sky_pick_init(void)
{
    sky_init();
    sky = (Sky_Pick_t){ .state = ARM_SKY_IDLE };
}

bool arm_sky_pick_start(void)
{
    if ((sky.state != ARM_SKY_IDLE) && (sky.state != ARM_SKY_READY))
    {
        return false;
    }
    sky.state = ARM_SKY_GRIPPING;
    return true;
}

bool arm_sky_flip_add(int32_t steps)
{
    const int64_t total = (int64_t)sky.pending_steps + steps;
    if ((total < INT32_MIN) || (total > INT32_MAX))
    {
        return false;
    }
    sky.pending_steps = (int32_t)total;
    return true;
}

void arm_sky_suction_set(bool on)
{
    sky.suction_on = on;
}

static void sky_pick_advance(void)
{
    switch (sky.state)
    {
        case ARM_SKY_GRIPPING:
            if (sky_home())
            {
                sky.suction_on = true;
                sky.state      = ARM_SKY_LOWERING;
            }
            break;

        case ARM_SKY_LOWERING:
            if (sky_home() && sky_dm_at_target(false, SKY_DM_TOL_RAD))
            {
                sky_grip_init();
                sky.state = ARM_SKY_OPENING;
            }
            break;

        case ARM_SKY_OPENING:
            if (sky_grip_confirm_zero())
            {
                sky.opened_ms = BSP_GetTickMs();
                sky.state     = ARM_SKY_WAITING;
            }
            break;

        case ARM_SKY_WAITING:
            if (((BSP_GetTickMs() - sky.opened_ms) >= SKY_RELEASE_HOLD_MS) &&
                sky_dm_at_target(false, SKY_DM_TOL_RAD))
            {
                sky.state = ARM_SKY_RAISING;
            }
            break;

        case ARM_SKY_RAISING:
            if (sky_dm_at_target(true, SKY_DM_TOL_RAD))
            {
                sky.state = ARM_SKY_READY;
            }
            break;

        case ARM_SKY_IDLE:
        case ARM_SKY_READY:
            break;
    }
}

static void sky_pick_dm_run(void)
{
    switch (sky.state)
    {
        case ARM_SKY_IDLE:
            sky_dm_standby();
            break;
        case ARM_SKY_GRIPPING:
            sky_dm_hold_position();
            break;
        case ARM_SKY_LOWERING:
        case ARM_SKY_OPENING:
        case ARM_SKY_WAITING:
            dm_turnback();
            break;
        case ARM_SKY_RAISING:
        case ARM_SKY_READY:
            dm_trun();
            break;
    }
}

static void sky_pick_suction_run(void)
{
    if (sky.suction_on)
    {
        (void)bsp_sky_suction_grip();
    }
    else
    {
        (void)bsp_sky_suction_release();
    }
}

static void sky_pick_flip_run(void)
{
    if ((sky.state != ARM_SKY_READY) || !sky_dm_at_target(true, SKY_DM_TOL_RAD))
    {
        sky_flip_pause();
        return;
    }

    sky_flip_run(sky.pending_steps);
    sky.pending_steps = 0;
}

Arm_Sky_State_e arm_sky_pick_run(void)
{
    sky_pick_advance();
    sky_pick_dm_run();
    sky_pick_suction_run();
    sky_pick_flip_run();
    return sky.state;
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
