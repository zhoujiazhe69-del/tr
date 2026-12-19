#include "bsp_usb.h"

#include <stddef.h>

/* 当前F407未生成USB Device及CDC协议栈。 */
bool BSP_USB_IsConfigured(void)
{
    return false;
}

BSP_Status BSP_USB_Transmit(uint8_t *data, uint16_t length)
{
    (void)length;
    if (data == NULL)
    {
        return BSP_INVALID_ARGUMENT;
    }
    return BSP_UNSUPPORTED;
}
