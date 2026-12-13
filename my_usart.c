#include "my_usart.h"

#define DBUS_FRAME_LEN   18      /* 一帧 18 字节 */
#define DBUS_TIMEOUT_MS  100

#define DBUS_HAS_HEADER  0

uint8_t rx_buf[2][DBUS_FRAME_LEN];
uint8_t rx_index   = 0;
uint8_t full_index = 0;
uint8_t frame_ready = 0;
     

Remote_t remote;
uint32_t last_frame_tick = 0;

uint8_t  dbus_last_idx = 0;        /* 解析的是哪一片缓冲，应在 0/1 交替 */
int16_t  ch0_min =  2000;
int16_t  ch0_max = -2000;

/* 初始化 */
void DBUS_Init(void)
{
    memset(&remote, 0, sizeof(remote));
    memset(rx_buf, 0, sizeof(rx_buf));

    HAL_UARTEx_ReceiveToIdle_DMA(&huart5, rx_buf[0], DBUS_FRAME_LEN);
    __HAL_DMA_DISABLE_IT(&hdma_uart5_rx, DMA_IT_HT);   /* 关半满中断 */
}

/* 接收回调 */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    if (huart != &huart5) return;

    full_index = rx_index;
    rx_index  ^= 1;
    frame_ready = 1;

    memset(rx_buf[rx_index], 0, DBUS_FRAME_LEN);
    HAL_UARTEx_ReceiveToIdle_DMA(&huart5, rx_buf[rx_index], DBUS_FRAME_LEN);
    __HAL_DMA_DISABLE_IT(&hdma_uart5_rx, DMA_IT_HT);
}

/* 解析：2ms 任务里调用 */
void DBUS_Task(void)
{
    uint8_t  i;
    uint8_t *p;
    uint16_t raw[4];

    if (frame_ready)
    {
        frame_ready = 0;
        p = rx_buf[full_index];

		dbus_last_idx = full_index;

        raw[0] = (uint16_t)(p[0] | (p[1] << 8)) & 0x07FF;
        raw[1] = (uint16_t)((p[1] >> 3) | (p[2] << 5)) & 0x07FF;
        raw[2] = (uint16_t)((p[2] >> 6) | (p[3] << 2) | (p[4] << 10)) & 0x07FF;
        raw[3] = (uint16_t)((p[4] >> 1) | (p[5] << 7)) & 0x07FF;

        for (i = 0; i < 4; i++)
        {
            remote.ch[i] = (int16_t)raw[i] - 1024;   /* 摇杆中位 1024 */
        }

if (remote.ch[0] < ch0_min) ch0_min = remote.ch[0];
if (remote.ch[0] > ch0_max) ch0_max = remote.ch[0];

        remote.s1 = (p[5] >> 4) & 0x03;   /* 右上拨杆 */
        remote.s2 = (p[5] >> 6) & 0x03;   /* 左上拨杆 */

        last_frame_tick = HAL_GetTick();
        remote.online = 1;
    }

    /* 断连保护 */
    if ((HAL_GetTick() - last_frame_tick) > DBUS_TIMEOUT_MS)
    {
        remote.online = 0;
    }
}