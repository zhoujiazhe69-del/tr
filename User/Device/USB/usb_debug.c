#include "usb_debug.h"

static uint8_t usb_debug_tx_queue[USB_DEBUG_TX_QUEUE_SIZE];
static volatile uint16_t usb_debug_tx_head;
static volatile uint16_t usb_debug_tx_tail;
static uint8_t usb_debug_tx_packet[USB_DEBUG_TX_PACKET_SIZE];
static volatile uint16_t usb_debug_tx_length;
static volatile bool usb_debug_tx_active;

static uint16_t USB_Debug_Tx_Used(void)
{
    uint16_t head = usb_debug_tx_head;
    uint16_t tail = usb_debug_tx_tail;

    if (head >= tail)
    {
        return (uint16_t)(head - tail);
    }

    return (uint16_t)(USB_DEBUG_TX_QUEUE_SIZE - tail + head);
}

void USB_Debug_Init(void)
{
    usb_debug_tx_head = 0U;
    usb_debug_tx_tail = 0U;
    usb_debug_tx_length = 0U;
    usb_debug_tx_active = false;
}

bool USB_Debug_Write(const uint8_t *data, uint16_t length)
{
    uint16_t free_space;
    uint16_t index;

    if (length == 0U)
    {
        return true;
    }

    if (data == NULL)
    {
        return false;
    }

    free_space = (uint16_t)((USB_DEBUG_TX_QUEUE_SIZE - 1U) -
                            USB_Debug_Tx_Used());
    if (length > free_space)
    {
        return false;
    }

    for (index = 0U; index < length; index++)
    {
        usb_debug_tx_queue[usb_debug_tx_head] = data[index];
        usb_debug_tx_head = (uint16_t)((usb_debug_tx_head + 1U) %
                                       USB_DEBUG_TX_QUEUE_SIZE);
    }

    return true;
}

void USB_Debug_Process(void)
{
    uint16_t queued_length;
    uint16_t index;
    uint16_t queue_position;
    uint8_t transmit_result;

    if (usb_debug_tx_active)
    {
        return;
    }

    if ((hUsbDeviceHS.dev_state != USBD_STATE_CONFIGURED) ||
        (hUsbDeviceHS.pClassData == NULL))
    {
        return;
    }

    queued_length = USB_Debug_Tx_Used();
    if (queued_length == 0U)
    {
        return;
    }

    if (queued_length > USB_DEBUG_TX_PACKET_SIZE)
    {
        queued_length = USB_DEBUG_TX_PACKET_SIZE;
    }

    queue_position = usb_debug_tx_tail;
    for (index = 0U; index < queued_length; index++)
    {
        usb_debug_tx_packet[index] = usb_debug_tx_queue[queue_position];
        queue_position = (uint16_t)((queue_position + 1U) %
                                    USB_DEBUG_TX_QUEUE_SIZE);
    }

    usb_debug_tx_length = queued_length;
    usb_debug_tx_active = true;
    transmit_result = CDC_Transmit_HS(usb_debug_tx_packet, queued_length);
    if (transmit_result != USBD_OK)
    {
        usb_debug_tx_length = 0U;
        usb_debug_tx_active = false;
    }
}

void USB_Debug_TxComplete(void)
{
    if (!usb_debug_tx_active)
    {
        return;
    }

    usb_debug_tx_tail = (uint16_t)((usb_debug_tx_tail + usb_debug_tx_length) %
                                   USB_DEBUG_TX_QUEUE_SIZE);
    usb_debug_tx_length = 0U;
    usb_debug_tx_active = false;
}
