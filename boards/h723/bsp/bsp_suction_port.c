#include "bsp_suction.h"

#include "main.h"

/* 继电器高电平吸合。接线或换板时，在对应板的 CubeMX 中把引脚设为
 * GPIO 输出，初始电平为 Low。天空标签为 SUCTION_EN，球标签为 BALL_SUCTION_EN。 */
static BSP_Status sky_suction_write(GPIO_PinState level)
{
#if defined(SUCTION_EN_GPIO_Port) && defined(SUCTION_EN_Pin)
    HAL_GPIO_WritePin(SUCTION_EN_GPIO_Port, SUCTION_EN_Pin, level);
    return BSP_OK;
#else
    (void)level;
    return BSP_UNSUPPORTED;
#endif
}

BSP_Status bsp_sky_suction_grip(void)
{
    return sky_suction_write(GPIO_PIN_SET);
}

BSP_Status bsp_sky_suction_release(void)
{
    return sky_suction_write(GPIO_PIN_RESET);
}

static BSP_Status ball_suction_write(GPIO_PinState level)
{
#if defined(BALL_SUCTION_EN_GPIO_Port) && defined(BALL_SUCTION_EN_Pin)
    HAL_GPIO_WritePin(BALL_SUCTION_EN_GPIO_Port, BALL_SUCTION_EN_Pin, level);
    return BSP_OK;
#else
    (void)level;
    return BSP_UNSUPPORTED;
#endif
}

BSP_Status bsp_ball_suction_grip(void)
{
    return ball_suction_write(GPIO_PIN_SET);
}

BSP_Status bsp_ball_suction_release(void)
{
    return ball_suction_write(GPIO_PIN_RESET);
}

static BSP_Status ground_suction_write(GPIO_PinState level)
{
#if defined(GROUND_SUCTION_EN_GPIO_Port) && defined(GROUND_SUCTION_EN_Pin)
    HAL_GPIO_WritePin(GROUND_SUCTION_EN_GPIO_Port, GROUND_SUCTION_EN_Pin, level);
    return BSP_OK;
#else
    (void)level;
    return BSP_UNSUPPORTED;
#endif
}

BSP_Status bsp_ground_suction_grip(void)
{
    return ground_suction_write(GPIO_PIN_SET);
}

BSP_Status bsp_ground_suction_release(void)
{
    return ground_suction_write(GPIO_PIN_RESET);
}
