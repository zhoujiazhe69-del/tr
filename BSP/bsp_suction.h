#ifndef BSP_SUCTION_H
#define BSP_SUCTION_H

#include "bsp_types.h"

/* GPIO 初始化后调用。高电平吸合继电器，低电平断开继电器。
 * 引脚待定时返回 BSP_UNSUPPORTED。 */
BSP_Status bsp_sky_suction_grip(void);
BSP_Status bsp_sky_suction_release(void);

BSP_Status bsp_ball_suction_grip(void);
BSP_Status bsp_ball_suction_release(void);

BSP_Status bsp_ground_suction_grip(void);
BSP_Status bsp_ground_suction_release(void);

#endif /* BSP_SUCTION_H */
