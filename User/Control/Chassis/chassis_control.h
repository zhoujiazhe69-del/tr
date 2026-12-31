#ifndef _CHASSIS_CONTROL_H
#define _CHASSIS_CONTROL_H

#include <stdint.h>
#include <stddef.h>

#include "dji_motor.h"
#include "qmath.h"

#define PI    3.1415926f
#define THETA 0.7071
#define sin60 0.86600254
#define cos60 0.50000000

#define HELM_ECD_PER_ROUND     8192
#define HELM_ECD_HALF_ROUND    4096
#define HELM_ECD_QUARTER_ROUND 2048

/*======================三舵轮======================*/
#define HELM_LF_ZERO_ECD_3 0
#define HELM_RF_ZERO_ECD_3 0
#define HELM_MB_ZERO_ECD_3 0

#define HELM_LF_DIRECTION_3 1
#define HELM_RF_DIRECTION_3 1
#define HELM_MB_DIRECTION_3 1

/*======================四舵轮======================*/
#define HELM_LF_ZERO_ECD_4 0
#define HELM_RF_ZERO_ECD_4 0
#define HELM_LB_ZERO_ECD_4 0
#define HELM_RB_ZERO_ECD_4 0

#define HELM_LF_DIRECTION_4 1
#define HELM_RF_DIRECTION_4 1
#define HELM_LB_DIRECTION_4 1
#define HELM_RB_DIRECTION_4 1

int16_t Min_ecd_distance(int16_t target_ecd, int16_t current_ecd, int16_t *wheel_speed);

void Helm_Control_4(int16_t *lf_speed, int16_t *lf_ecd,
                    int16_t *rf_speed, int16_t *rf_ecd,
                    int16_t *lb_speed, int16_t *lb_ecd,
                    int16_t *rb_speed, int16_t *rb_ecd,
                    int16_t vx_set, int16_t vy_set, int16_t vw_set);

void Helm_Control_3(int16_t *lf_speed, int16_t *lf_ecd,
                    int16_t *rf_speed, int16_t *rf_ecd,
                    int16_t *mb_speed, int16_t *mb_ecd,
                    int16_t vx_set, int16_t vy_set, int16_t vw_set);

void Wheel_Control(int16_t vx, int16_t vy, int16_t vw,
                   int16_t *lf_speed, int16_t *rf_speed,
                   int16_t *rb_speed, int16_t *lb_speed);

#endif
