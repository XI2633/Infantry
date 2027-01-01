#ifndef _REMOTE_H_
#define _REMOTE_H_

#include "main.h"

#define right_center 3
#define right_up  1
#define right_down 2

#define left_center 3
#define left_up  1
#define left_down 2

extern char message[18];

void REMOTE_RECEIVE(unsigned char *RxMsg);
typedef struct {
    int16_t ch0;  
    int16_t ch1;  
    int16_t ch2;  
    int16_t ch3;  
    int8_t s1;    
    int8_t s2; 
    int16_t mouse_x;
	int16_t mouse_y;
	int16_t mouse_z;
	uint8_t press_l;
	uint8_t press_r;
	int16_t key_v;
	int flag;
} Remote;

typedef struct{
	
	uint32_t can_time;
	uint32_t remote_time;
	uint32_t time;
	int flag;
	
}eTime_out;

extern eTime_out Time_out;

extern Remote remote;




void Remote_Init(void);

void Remote_check(void);

void Remote_Control(void);

float angle_cal_yaw(float angle_now,int16_t channel);     
float angle_cal_pitch(float angle_now,int16_t channel); 
void  Remote_Clear(void);
void Remote_StartReceive(void);
#endif


