#include "chassis_control.h"

static int16_t my_abs(int16_t value)
{
  return (value>=0)?value:(int16_t)(-value);
}

/*--------------------------------------------------舵轮底盘控制------------------------------------------------------------*/
int16_t Min_ecd_distance(int16_t target_ecd,int16_t current_ecd,int16_t *wheel_speed)
{
  int32_t ecd_distance;

  if(wheel_speed == NULL)
  {
    return 0;
  }

  ecd_distance = (int32_t)target_ecd-current_ecd;

  /*先处理编码器零点回绕，将目标与当前角度的差值限制在正负半圈以内*/
  while(ecd_distance > HELM_ECD_HALF_ROUND)
  {
    ecd_distance -= HELM_ECD_PER_ROUND;
  }
  while(ecd_distance < -HELM_ECD_HALF_ROUND)
  {
    ecd_distance += HELM_ECD_PER_ROUND;
  }

  /*舵向旋转180度并反转轮速时运动方向不变，以此将舵向转动限制在正负90度以内*/
  if(ecd_distance > HELM_ECD_QUARTER_ROUND)
  {
    ecd_distance -= HELM_ECD_HALF_ROUND;
    *wheel_speed = -*wheel_speed;
  }
  else if(ecd_distance < -HELM_ECD_QUARTER_ROUND)
  {
    ecd_distance += HELM_ECD_HALF_ROUND;
    *wheel_speed = -*wheel_speed;
  }

  return (int16_t)ecd_distance;
}
void Helm_Control_3(int16_t *lf_speed,int16_t *lf_ecd,int16_t *rf_speed,int16_t *rf_ecd,int16_t *mb_speed,int16_t *mb_ecd,int16_t vx_set,int16_t vy_set,int16_t vw_set)
{
  /*轮向电机控制*/
  int16_t Cal_lf_speed = sqrt((pow((vx_set+vw_set*sin60),2)+pow((vy_set-vw_set*cos60),2)));
  int16_t Cal_rf_speed = sqrt((pow((vx_set-vw_set*sin60),2)+pow((vy_set-vw_set*cos60),2)));
  int16_t Cal_mb_speed = sqrt((pow((vx_set),2)+pow((vy_set+vw_set),2)));
  if(my_abs(vx_set) <= 20 && my_abs(vy_set) <= 20 && my_abs(vw_set) <= 20)
  {
    *lf_speed = 0;
    *rf_speed = 0;
    *mb_speed = 0;
  }
  else
  {
    *lf_speed = Cal_lf_speed;
    *rf_speed = Cal_rf_speed;
    *mb_speed = Cal_mb_speed;
  }
  /*舵向电机控制*/
  int16_t Cal_lf_angle = qatan2((vy_set-vw_set*cos60),(vx_set-vw_set*sin60))*180/PI*4096/180;
  int16_t Cal_rf_angle = qatan2((vy_set-vw_set*cos60),(vx_set+vw_set*sin60))*180/PI*4096/180;
  int16_t Cal_mb_angle = qatan2((vy_set+vw_set),(vx_set))*180/PI*4096/180;
  if(my_abs(vx_set) <= 20 && my_abs(vy_set) <= 20 && my_abs(vw_set) <= 20)
  {
    *lf_ecd = Min_ecd_distance(HELM_LF_ZERO_ECD_3,*lf_ecd,lf_speed);
    *rf_ecd = Min_ecd_distance(HELM_RF_ZERO_ECD_3,*rf_ecd,rf_speed);
    *mb_ecd = Min_ecd_distance(HELM_MB_ZERO_ECD_3,*mb_ecd,mb_speed);
  }
  else
  {
    *lf_ecd = Min_ecd_distance(HELM_LF_DIRECTION_3*Cal_lf_angle+HELM_LF_ZERO_ECD_3,*lf_ecd,lf_speed);
    *rf_ecd = Min_ecd_distance(HELM_RF_DIRECTION_3*Cal_rf_angle+HELM_RF_ZERO_ECD_3,*rf_ecd,rf_speed);
    *mb_ecd = Min_ecd_distance(HELM_MB_DIRECTION_3*Cal_mb_angle+HELM_MB_ZERO_ECD_3,*mb_ecd,mb_speed);
  }
}

void Helm_Control_4(int16_t *lf_speed,int16_t *lf_ecd,int16_t *rf_speed,int16_t *rf_ecd,int16_t *lb_speed,int16_t *lb_ecd,int16_t *rb_speed,int16_t *rb_ecd,int16_t vx_set,int16_t vy_set,int16_t vw_set)
{
  /*轮向电机控制*/
  int16_t Cal_lf_speed = sqrt((pow((vx_set+vw_set*THETA),2)+pow((vy_set-vw_set*THETA),2)));
  int16_t Cal_rf_speed = -sqrt((pow((vx_set-vw_set*THETA),2)+pow((vy_set-vw_set*THETA),2)));
  int16_t Cal_lb_speed = sqrt((pow((vx_set+vw_set*THETA),2)+pow((vy_set+vw_set*THETA),2)));
  int16_t Cal_rb_speed = sqrt((pow((vx_set-vw_set*THETA),2)+pow((vy_set+vw_set*THETA),2)));
  if(my_abs(vx_set) <= 20 && my_abs(vy_set) <= 20 && my_abs(vw_set) <= 20)
  {
    *lf_speed = 0;
    *rf_speed = 0;
    *lb_speed = 0;
    *rb_speed = 0;
  }
  else
  {
    *lf_speed = Cal_lf_speed;
    *rf_speed = Cal_rf_speed;
    *lb_speed = Cal_lb_speed;
    *rb_speed = Cal_rb_speed;
  }
  /*舵向电机控制*/
  int16_t Cal_lf_angle = qatan2((vy_set-vw_set*THETA),(vx_set+vw_set*THETA))*180/PI*4096/180;
  int16_t Cal_rf_angle = qatan2((vy_set-vw_set*THETA),(vx_set-vw_set*THETA))*180/PI*4096/180;
  int16_t Cal_lb_angle = qatan2((vy_set+vw_set*THETA),(vx_set+vw_set*THETA))*180/PI*4096/180;
  int16_t Cal_rb_angle = qatan2((vy_set+vw_set*THETA),(vx_set-vw_set*THETA))*180/PI*4096/180;

  if(my_abs(vx_set) <= 20 && my_abs(vy_set) <= 20 && my_abs(vw_set) <= 20)
  {
    *lf_ecd = Min_ecd_distance(HELM_LF_ZERO_ECD_4,*lf_ecd,lf_speed);
    *rf_ecd = Min_ecd_distance(HELM_RF_ZERO_ECD_4,*rf_ecd,rf_speed);
    *lb_ecd = Min_ecd_distance(HELM_LB_ZERO_ECD_4,*lb_ecd,lb_speed);
    *rb_ecd = Min_ecd_distance(HELM_RB_ZERO_ECD_4,*rb_ecd,rb_speed);
  }
  else
  {
    *lf_ecd = Min_ecd_distance(HELM_LF_DIRECTION_4*Cal_lf_angle+HELM_LF_ZERO_ECD_4,*lf_ecd,lf_speed);
    *rf_ecd = Min_ecd_distance(HELM_RF_DIRECTION_4*Cal_rf_angle+HELM_RF_ZERO_ECD_4,*rf_ecd,rf_speed);
    *lb_ecd = Min_ecd_distance(HELM_LB_DIRECTION_4*Cal_lb_angle+HELM_LB_ZERO_ECD_4,*lb_ecd,lb_speed);
    *rb_ecd = Min_ecd_distance(HELM_RB_DIRECTION_4*Cal_rb_angle+HELM_RB_ZERO_ECD_4,*rb_ecd,rb_speed);
  }
}


/*--------------------------------------------------麦轮底盘控制------------------------------------------------------------*/
void Wheel_Control(int16_t vx, int16_t vy, int16_t vw,int16_t *lf_speed,int16_t *rf_speed,int16_t *rb_speed,int16_t *lb_speed)
{
    int16_t LF_WHEEL_SPEED = *lf_speed;
    int16_t RF_WHEEL_SPEED = *rf_speed;
    int16_t RB_WHEEL_SPEED = *rb_speed;
    int16_t LB_WHEEL_SPEED = *lb_speed;

    int lf_dir = 1;
    int rf_dir = -1;
    int lb_dir = -1;
    int rb_dir = 1;

    float scale_factor;
    float max_speed;

    LF_WHEEL_SPEED = lf_dir*(vy + vx + vw);
    RF_WHEEL_SPEED = rf_dir*(vy - vx - vw);
    RB_WHEEL_SPEED = rb_dir*(vy + vx - vw);
    LB_WHEEL_SPEED = lb_dir*(vy - vx + vw);

    if(LF_WHEEL_SPEED < 200 && LF_WHEEL_SPEED > -200)
    {
        LF_WHEEL_SPEED = 0;
    }
    if(RF_WHEEL_SPEED < 200 && RF_WHEEL_SPEED > -200)
    {
        RF_WHEEL_SPEED = 0;
    }
    if(RB_WHEEL_SPEED < 200 && RB_WHEEL_SPEED > -200)
    {
        RB_WHEEL_SPEED = 0;
    }
    if(LB_WHEEL_SPEED < 200 && LB_WHEEL_SPEED > -200)
    {
        LB_WHEEL_SPEED = 0;
    }

    max_speed = LF_WHEEL_SPEED;
    if (max_speed < 0.0f) max_speed = -max_speed;
    if (RF_WHEEL_SPEED > max_speed) max_speed = RF_WHEEL_SPEED;
    if (-RF_WHEEL_SPEED > max_speed) max_speed = -RF_WHEEL_SPEED;
    if (RB_WHEEL_SPEED > max_speed) max_speed = RB_WHEEL_SPEED;
    if (-RB_WHEEL_SPEED > max_speed) max_speed = -RB_WHEEL_SPEED;
    if (LB_WHEEL_SPEED > max_speed) max_speed = LB_WHEEL_SPEED;
    if (-LB_WHEEL_SPEED > max_speed) max_speed = -LB_WHEEL_SPEED;

    if (max_speed > M3508_OUTPUT_MAX)
    {
        scale_factor = (float)M3508_OUTPUT_MAX / max_speed;
        LF_WHEEL_SPEED *= scale_factor;
        RF_WHEEL_SPEED *= scale_factor;
        RB_WHEEL_SPEED *= scale_factor;
        LB_WHEEL_SPEED *= scale_factor;
    }

    /*将计算结果写回上层传入的四个轮速变量*/
    *lf_speed = LF_WHEEL_SPEED;
    *rf_speed = RF_WHEEL_SPEED;
    *rb_speed = RB_WHEEL_SPEED;
    *lb_speed = LB_WHEEL_SPEED;
}
