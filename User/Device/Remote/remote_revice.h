#ifndef REMOTE_REVICE_H
#define REMOTE_REVICE_H

#include <stdbool.h>
#include <stdint.h>

enum
{
    RC_GEAR_LOW = 1,
    RC_GEAR_MID,
    RC_GEAR_HIGH
};

typedef union
{
    int16_t ch[16];

    struct
    {
        int16_t right_x;    /* ch[0]  右摇杆 X */
        int16_t right_y;    /* ch[1]  右摇杆 Y */
        int16_t left_y;     /* ch[2]  左摇杆 Y */
        int16_t left_x;     /* ch[3]  左摇杆 X */
        int16_t A;          /* ch[4]  开关 A，0 或 1 */
        int16_t E;          /* ch[5]  开关 E，1～3 档 */
        int16_t F;          /* ch[6]  开关 F，1～3 档 */
        int16_t B;          /* ch[7]  开关 B，0 或 1 */
        int16_t C;          /* ch[8]  开关 C，1～3 档 */
        int16_t S2;         /* ch[9]  旋钮 S2 */
        int16_t D;          /* ch[10] 开关 D，0 或 1 */
        int16_t S1;         /* ch[11] 旋钮 S1 */
        int16_t reserve_12; /* ch[12] 暂未定义 */
        int16_t reserve_13; /* ch[13] 暂未定义 */
        int16_t reserve_14; /* ch[14] 暂未定义 */
        int16_t reserve_15; /* ch[15] 暂未定义 */
    };
} ELRS_t;

void RC_Receive(void);
/* 启动或串口接收错误后，收到一帧通道数据才返回 true。 */
bool RC_HasFrame(void);

extern volatile ELRS_t Elrs;

#endif /* REMOTE_REVICE_H */
