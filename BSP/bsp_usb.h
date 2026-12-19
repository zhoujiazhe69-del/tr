#ifndef BSP_USB_H
#define BSP_USB_H
#include <stdbool.h>
#include <stdint.h>
#include "bsp_types.h"

bool BSP_USB_IsConfigured(void);
BSP_Status BSP_USB_Transmit(uint8_t *data, uint16_t length);
#endif
