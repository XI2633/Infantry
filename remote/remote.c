#include "remote.h"
#include "main.h"
#include "pid.h"
#include "usart.h"
#include "gimbal.h"
#include "task_start.h"
#include "can.h"
#include "can_init.h"
#include "freertos.h"
#include "task.h"
#include "user_init.h"

#define RESPONSE_SPEED_X 0.15f
#define RESPONSE_SPEED_Y 0.1f

char message[18];


Remote remote;
eTime_out Time_out;



/* 启动/重启 USART3 的 IDLE + DMA 接收。 */
void Remote_StartReceive(void)
{
	if (HAL_UARTEx_ReceiveToIdle_DMA(&huart3, (uint8_t *)message, sizeof(message)) != HAL_OK)
	{
		(void)HAL_UART_AbortReceive(&huart3);
		(void)HAL_UARTEx_ReceiveToIdle_DMA(&huart3, (uint8_t *)message, sizeof(message));
	}

	/* HAL_UARTEx_ReceiveToIdle_DMA 会顺带打开 DMA 半传输中断：
	 * 收到 9 字节就会回调 HAL_UARTEx_RxEventCallback(Size=9)，而回调里又会重启接收，
	 * 把正在接收的一帧打断，导致 18 字节的 DBUS 帧永远凑不齐、永远解析不到。
	 * 这里启动后立即关掉半传输中断，只保留传输完成/错误中断，一帧结束靠 IDLE/TC 通知。 */
	if (huart3.hdmarx != NULL)
	{
		__HAL_DMA_DISABLE_IT(huart3.hdmarx, DMA_IT_HT);
	}
}

void Remote_Init(void)
{
	Remote_StartReceive();
}

static void Remote_ParseFrame(void)
{
	remote.ch0 = ((int16_t)message[0] | ((int16_t)message[1] << 8)) & 0x07FF;
	remote.ch1 = (((int16_t)message[1] >> 3) | ((int16_t)message[2] << 5)) & 0x07FF;
	remote.ch2 = (((int16_t)message[2] >> 6) | ((int16_t)message[3] << 2) | (message[4] << 10)) & 0x07FF;
	remote.ch3 = (((int16_t)message[4] >> 1) | ((int16_t)message[5] << 7)) & 0x07FF;

	remote.s1 = (message[5] >> 4 & 0x000C) >> 2;
	remote.s2 = (message[5] >> 4 & 0x0003);

	remote.mouse_x = ((int16_t)message[6]) | ((int16_t)message[7] << 8);
	remote.mouse_y = ((int16_t)message[8]) | ((int16_t)message[9] << 8);
	remote.mouse_z = ((int16_t)message[10]) | ((int16_t)message[11] << 8);
	remote.press_l = message[12];
	remote.press_r = message[13];
	remote.key_v = ((int16_t)message[14]) | ((int16_t)message[15] << 8);

	if (remote.ch0 >1190 && remote.ch1 < 1300 && remote.s1 <= 3 && remote.s1 >= 0 && remote.s2 <= 3 && remote.s2 >= 0 && remote.flag == 0)
	{
		remote.flag = 1;
	}
}

/* IDLE 分帧：长度正好 18 才解析；半帧/错位直接丢弃，下一帧自动重新对齐。 */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
	if (huart != &huart3)
	{
		return;
	}
    status.remote=1;
	Time_out.remote_time = xTaskGetTickCountFromISR();

	if (Size == sizeof(message))
	{
		Remote_ParseFrame();
	}

	Remote_StartReceive();
}

/* 发生 ORE/FE/NE 后 HAL 会结束接收，这里强制重启，避免必须断电。 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
	if (huart == &huart3)
	{
		/* 错误路径下 HAL 已经结束接收；若重启返回 BUSY，Remote_StartReceive 里会先 Abort。 */
		Remote_StartReceive();
	}
}


void Remote_check()
{
	 Time_out.flag=0;
	 Time_out.time=xTaskGetTickCount();
	 if(Time_out.time-Time_out.can_time>20 || Time_out.time-Time_out.remote_time>20)
	 {
		 Time_out.flag=1;
	 }
	
}

float angle_cal_yaw(float angle_now, int16_t channel)
{
     float set_pre=angle_now + (float)(channel-1024)/660.0f*RESPONSE_SPEED_X*10;
     while(set_pre>179.5f)
		 {
            set_pre-=360.0f;
		 }

     while(set_pre<-179.5f)  
		 {
           set_pre+=360.0f;
		 }			 

     return set_pre;
}

float angle_cal_pitch(float angle_now, int16_t channel)
{
     float set_pre=angle_now - (float)(channel-1024)/660.0f*RESPONSE_SPEED_Y*10;
     if(set_pre>pitch_max)
        set_pre=pitch_max;
     else if(set_pre<pitch_min)   
        set_pre=pitch_min;
     return set_pre;
}

void Remote_Clear(void)
{
	remote.ch0 = 1024;
	remote.ch1 = 1024;
	remote.ch2 = 1024;
	remote.ch3 = 1024;
	remote.s1 = left_down;
	remote.s2 = right_down;
	remote.mouse_x = 0;
	remote.mouse_y = 0;
	remote.mouse_z = 0;
	remote.press_l = 0;
	remote.press_r = 0;
	remote.key_v = 0;
}