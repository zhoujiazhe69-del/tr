#ifndef USB_DEBUG_H
#define USB_DEBUG_H

#include <stdbool.h>
#include <stdint.h>
#include "usb_device.h"
#include "usbd_cdc_if.h"

#include <stddef.h>

extern USBD_HandleTypeDef hUsbDeviceHS;

#define USB_DEBUG_TX_QUEUE_SIZE  1024U
#define USB_DEBUG_TX_PACKET_SIZE 512U

void USB_Debug_Init(void);
bool USB_Debug_Write(const uint8_t *data, uint16_t length);
void USB_Debug_Process(void);
void USB_Debug_TxComplete(void);

#endif
