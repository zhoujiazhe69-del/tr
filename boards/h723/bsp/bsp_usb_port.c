#include "bsp_usb.h"
#include "board_config.h"
#include "usb_device.h"
#include "usbd_cdc_if.h"

extern USBD_HandleTypeDef hUsbDeviceHS;

bool BSP_USB_IsConfigured(void)
{
    return board_config.usb_available &&
           hUsbDeviceHS.dev_state == USBD_STATE_CONFIGURED &&
           hUsbDeviceHS.pClassData != NULL;
}
BSP_Status BSP_USB_Transmit(uint8_t *data, uint16_t length)
{
    if (data == NULL)
    {
        return BSP_INVALID_ARGUMENT;
    }
    if (!board_config.usb_available)
    {
        return BSP_UNSUPPORTED;
    }
    uint8_t status = CDC_Transmit_HS(data, length);
    if (status == USBD_OK)
    {
        return BSP_OK;
    }
    return status == USBD_BUSY ? BSP_BUSY : BSP_ERROR;
}
