#include "my_can.h"
#include "BMI088.h"     
extern BMI088 imu;       

Motor_t motor[4] = {0};
PID_t Angle_pid = {0};
PID_t Current_pid[4] = {0};
/* CAN, PID初始化*/
void Init_Can(void)
{   /* FDCAN过滤器 */
    FDCAN_FilterTypeDef sf = {0};
    sf.IdType       = FDCAN_STANDARD_ID;
    sf.FilterIndex  = 0;                    
    sf.FilterType   = FDCAN_FILTER_RANGE;   
    sf.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    sf.FilterID1    = 0x201;         
    sf.FilterID2    = 0x204;          
    if (HAL_FDCAN_ConfigFilter(&hfdcan1, &sf) != HAL_OK)
    {
        Error_Handler();
    }
    if (HAL_FDCAN_ConfigGlobalFilter(&hfdcan1,
            FDCAN_REJECT, FDCAN_REJECT,
            FDCAN_FILTER_REMOTE, FDCAN_REJECT_REMOTE) != HAL_OK)
    {
        Error_Handler();
    }
    if (HAL_FDCAN_Start(&hfdcan1) != HAL_OK)
    {
        Error_Handler();
    }
    HAL_FDCAN_ActivateNotification(&hfdcan1, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0);
    HAL_FDCAN_ActivateNotification(&hfdcan1,
    FDCAN_IT_BUS_OFF | FDCAN_IT_ERROR_PASSIVE | FDCAN_IT_ERROR_WARNING, 0);
    /* PID初始化 */
    PID_Param_Init(&Angle_pid, 5.0f, 0.0f, 0.0f, 1000.0f, 0.0f);
 
   for (uint8_t i = 0; i < 4; i++)      
		{
    PID_Param_Init(&Current_pid[i], 2.0f, 0.1f, 0.0f, 16384.0f, 6000.0f);
		}
}
//半圈判断
float Shortest_Path(float target, float now)
{
    float err = target - now;
    while (err >  3.14159265f) err -= 6.2831853f;
    while (err < -3.14159265f) err += 6.2831853f;
    return err;
}

void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *h, uint32_t RxFifo0ITs)
{
    FDCAN_RxHeaderTypeDef rx;
    uint8_t d[8];
 
    if (h->Instance != FDCAN1) return;
    /* 解析报文 */
    while (HAL_FDCAN_GetRxMessage(h, FDCAN_RX_FIFO0, &rx, d) == HAL_OK)
    {
        if (rx.Identifier < 0x201 || rx.Identifier > 0x204) continue;
        uint8_t i = (uint8_t)(rx.Identifier - 0x201);
        
        motor[i].angle      = (uint16_t)((d[0] << 8) | d[1]);
        motor[i].speed      = (int16_t) ((d[2] << 8) | d[3]);
        motor[i].current    = (int16_t) ((d[4] << 8) | d[5]);
        motor[i].TEMP = d[6];
        motor[i].rx_cnt++;          /*时间戳++*/
    }
}

int16_t iq;
float speed_ref;
int32_t e;
 
/* 检查电机是否在线 */
uint8_t chassis_ok = 0;

void Motor_Online_Check(void)
{
    static uint16_t lost_cnt[4] = {0};

    for (uint8_t i = 0; i < 4; i++)
    {
        if (motor[i].rx_cnt != motor[i].rx_cnt_last)
        {
            motor[i].rx_cnt_last = motor[i].rx_cnt;
            lost_cnt[i] = 0;
            motor[i].online = 1;
						iq = 0;
        }
        else if (lost_cnt[i] < MOTOR_LOST_TICKS)
        {
            lost_cnt[i]++;
            if (lost_cnt[i] >= MOTOR_LOST_TICKS) {motor[i].online = 0;}
        }
    }

    chassis_ok = remote.online;
    for (uint8_t i = 0; i < 4; i++)
    {
        if (!motor[i].online) chassis_ok = 0;
    }
}
/* 把摇杆值转换到-1~1，方便后续计算 */
float Switch_Norm(int16_t ch)
{
    float v = (float)ch / 660.0f;
    if (v > -0.08f && v < 0.08f) return 0.0f;
    if (v >= 0.0f) return (v - 0.08f) / (1.0f - 0.08f);
    return (v + 0.08f) / (1.0f - 0.08f);
}
/* 求两个数的最大值，方便后续溢出计算 */
float V_Max (float v1, float v2)
{
    if (v1 > v2) return v1;
    return v2;
}
/* 计算具体v数值 */
uint8_t g_mode = 0;               /* 0=停 1=全向 2=小陀螺 */
uint8_t yaw_ready    = 0;
uint8_t spin_ready = 0;
float SPIN_LAG_S = 0.020f;
float spin_yaw0  = 0.0f;
float yaw_target_u = 0.0f;
float head_i       = 0.0f;
float cmd_vx, cmd_vy, cmd_rads;
float HEAD_KP = 8.0f;
float spin_turn = 0.0f;

/* 半圈判断 */
static float Heading_Loop(float target_deg, float now_deg)
{
    float err = Shortest_Path(target_deg * 0.0174533f, now_deg * 0.0174533f);
    err *= YAW_SIGN;
		/* ±0.5° 死区 */
    if (err > -0.0087f && err < 0.0087f) { return 0.0f; }

    float out = HEAD_KP * err;
    if (out >  OMEGA_MAX) out =  OMEGA_MAX;  
    if (out < -OMEGA_MAX) out = -OMEGA_MAX;

    return out;
}
void V_Calculate(void)
{
    /* 模式 */
    if      (remote.s2 == 1) { g_mode = 0; }
    else if (remote.s2 == 3) { g_mode = 1; }
    else if (remote.s2 == 2) { g_mode	= 2; }
    else { g_mode = 0; }

    /* 左杆 */
    float vx_s =  Switch_Norm(remote.ch[3]) * V_MAX;
    float vy_s = -Switch_Norm(remote.ch[2]) * V_MAX;

    /* 右杆 */
    float turn = -Switch_Norm(remote.ch[0]) * 180.0f;

    /* 正方向模式 */
    float fo = 0.0f;
    if (remote.s1 == 1) { fo = 45.0f; }

    /* 防止开机乱动 */
    if (!yaw_ready) { yaw_target_u = imu.yaw + fo; yaw_ready = 1; }
    if (g_mode != 0) { yaw_target_u += turn * 0.002f; }

    float fo_rad = fo * 0.0174533f;
    float cf = cosf(fo_rad), sf = sinf(fo_rad);

    /* 摇杆坐标系(正方向) → IMU 坐标系 */
    float vx_i = vx_s * cf - vy_s * sf;
    float vy_i = vx_s * sf + vy_s * cf;

    cmd_vx = 0.0f; cmd_vy = 0.0f; cmd_rads = 0.0f;

    if (g_mode == 1)                            /* 全向 */
    {
        cmd_rads = Heading_Loop(yaw_target_u, imu.yaw + fo);  
        cmd_vx   = vx_i;
        cmd_vy   = vy_i;
    }
    else if (g_mode == 2)                       /* 小陀螺 */
    {
			if (!spin_ready)  
			{
					spin_yaw0 = imu.yaw;
					spin_turn = 0;
					spin_ready = 1; 
			}
			float lead  = OMEGA_MAX  * SPIN_LAG_S;              /* 补偿滞后，rad */
			/* 偏转正方向角 */
			spin_turn += turn * 0.002f;
			while (spin_turn > 180.0f) { spin_turn -= 360.0f; }
			while (spin_turn < -180.0f) { spin_turn += 360.0f; }
			
			float angle = (spin_turn - (imu.yaw - spin_yaw0)) * 0.0174533f - lead;

			cmd_rads = -OMEGA_MAX ;
			cmd_vx =  vx_i * cosf(angle) + vy_i * sinf(angle);
			cmd_vy = -vx_i * sinf(angle) + vy_i * cosf(angle);
    }
    else
    {
        head_i = 0.0f;
				spin_ready = 0; 
    }
	
		if (g_mode == 1 && fabsf(cmd_vx) + fabsf(cmd_vy) < 0.05f)
    {
        cmd_rads = 0.0f;
    }


    if (!chassis_ok)
    {
        cmd_vx = 0.0f; cmd_vy = 0.0f; cmd_rads = 0.0f;
        head_i = 0.0f;
      
    }
}

/* 计算电机转速 */
float v[4] = {0};
float KX[4] = {-0.7071f, -0.7071f, 0.7071f, 0.7071f};
float KY[4] = {0.7071f, -0.7071f, -0.7071f, 0.7071f};
void Motor_Calculate(void)
{
		
    float wlin[4];
    float maxv = 0.0f;

    /* 轮子沿滚动方向的线速度 */
    for (int i = 0; i < 4; i++)
    {
        wlin[i] = KX[i] * cmd_vx + KY[i] * cmd_vy + cmd_rads * CENTER_R;
        float a = wlin[i];
				if (wlin[i] < 0) { a = -wlin[i]; }
        if (a > maxv) maxv = a;
    }

    /* 超速处理 */
		if (g_mode == 2)
    {
				if (maxv > V_RADS_MAX)
				{
						float k = V_RADS_MAX / maxv;
						for (int i = 0; i < 4; i++) wlin[i] *= k;
				}
		}
		else
		{
				if (maxv > V_MAX)
				{
						float k = V_MAX / maxv;
						for (int i = 0; i < 4; i++) wlin[i] *= k;
				}
		}

    /* rpm */
    for (int i = 0; i < 4; i++)
    {
        v[i] = wlin[i] / WHEEL_R * 9.5493f * GEAR_RATIO;
    }
}


static const FDCAN_TxHeaderTypeDef tx_header = {
    .Identifier          = 0x200u,
    .IdType              = FDCAN_STANDARD_ID,
    .TxFrameType         = FDCAN_DATA_FRAME,
    .DataLength          = FDCAN_DLC_BYTES_8,
    .ErrorStateIndicator = FDCAN_ESI_ACTIVE,
    .BitRateSwitch       = FDCAN_BRS_OFF,
    .FDFormat            = FDCAN_CLASSIC_CAN,
    .TxEventFifoControl  = FDCAN_NO_TX_EVENTS,
};

void CAN_Send_ControlFrame(void)
{
    uint8_t t[8];

    for (int i = 0; i < 4; i++)
    {
        if (!chassis_ok || fabsf(v[i]) < 1.0f)
        {
            Current_pid[i].integral   = 0.0f;
            Current_pid[i].last_error = 0.0f;
            Current_pid[i].output     = 0.0f;
            iq = 0;
        }
        else
        {
            iq = (int16_t)Positional_PID(&Current_pid[i], v[i], (float)motor[i].speed);

        }
				/* 发送 */
        t[2 * i]     = (uint8_t)((uint16_t)iq >> 8);
        t[2 * i + 1] = (uint8_t)((uint16_t)iq & 0xFF);                 
    }
HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &tx_header, t);
}
