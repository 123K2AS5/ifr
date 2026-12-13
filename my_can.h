#ifndef __MY_CAN_H
#define __MY_CAN_H
#include "main.h"
#include "fdcan.h"
#include "pid_.h"
#include "math.h"
#include "my_usart.h"

#define MOTOR_LOST_TICKS   50u 
#define WHEEL_R      0.05f      /* 轮半径 */
#define CENTER_R     0.225f     /*车半径 */
#define V_MAX        0.70f      /* 底盘最大线速度 */
#define V_RADS_MAX   2.25f      /* 底盘最大自旋速度 */
#define GEAR_RATIO   19.0f      /* M3508 减速比 */
#define OMEGA_MAX    3.0f   /* 小陀螺速度 */
#define YAW_SIGN     -1.0f  /* 顺时针为负，逆时针为正 → +1 */
                
typedef struct
{
    uint16_t angle;    // 机械角度 0~8191
    int16_t  speed;    // 转速 rpm
    int16_t  current;  // 转矩电流原始值
		int16_t  TEMP;			//温度

    uint32_t rx_cnt;    //接收时间戳
    uint32_t rx_cnt_last;    //上次接收时间戳
    uint8_t  online;   //还在不在线
} Motor_t;

extern Motor_t motor[4];

void Init_Can (void);
void CAN_Send_ControlFrame(void);
float Shortest_Path(float target, float now);
void Motor_Online_Check(void);  /*检测在不在线*/
float Switch_Norm(int16_t ch);  /* 把摇杆值转换到-1~1，方便后续计算 */
float V_Max (float v1, float v2);
void V_Calculate(void);
void Motor_Calculate(void);
#endif
