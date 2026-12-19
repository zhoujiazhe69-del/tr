#ifndef BSP_CAN_PORT_H
#define BSP_CAN_PORT_H
#include "bsp_can.h"

/* Internal board contract; application code continues to use bsp_can.h. */
BSP_CAN_Status_e BSP_CAN_PortStart(BSP_CAN_Bus_e bus);
BSP_CAN_Status_e BSP_CAN_PortSend(BSP_CAN_Bus_e bus, const BSP_CAN_Frame_t *frame);
void BSP_CAN_DispatchRx(BSP_CAN_Bus_e bus, const BSP_CAN_Frame_t *frame);
#endif
