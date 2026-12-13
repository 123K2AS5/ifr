#ifndef __MY_USART_H
#define __MY_USART_H
#include "main.h"
#include "usart.h"
#include <string.h>


typedef struct
{
    int16_t ch[4];       /* 遥控器四个通道数据 */
    uint8_t s1;         /* 左上拨杆 */
    uint8_t s2;         /* 右拨杆 */
    uint8_t online;     /* 在不在线*/
} Remote_t;
 
extern Remote_t remote;
extern DMA_HandleTypeDef hdma_uart5_rx;
void DBUS_Init(void);
void DBUS_Task(void);   /* 2ms定时任务里调用 */


#endif
