#include "can_init.h"
#include "can.h"
#include "shoot.h"
#include "gimbal.h"

void CAN_INIT(CAN_HandleTypeDef *hcan)
	
{
    CAN_FilterTypeDef sFilterConfig;  
    if (hcan == &hcan1) {
    sFilterConfig.FilterBank = 0;     
    sFilterConfig.SlaveStartFilterBank = 14;  
    } else if (hcan == &hcan2) {
        sFilterConfig.FilterBank = 14;     
        sFilterConfig.SlaveStartFilterBank = 14;
    }               
    sFilterConfig.FilterMode = CAN_FILTERMODE_IDMASK; 
    sFilterConfig.FilterScale = CAN_FILTERSCALE_32BIT; 
    sFilterConfig.FilterIdHigh = 0x0000;           
    sFilterConfig.FilterIdLow = 0x0000;            
    sFilterConfig.FilterMaskIdHigh = 0x0000;       
    sFilterConfig.FilterMaskIdLow = 0x0000;        
    sFilterConfig.FilterFIFOAssignment = CAN_FILTER_FIFO0; 
    sFilterConfig.FilterActivation = ENABLE;   
//		sFilterConfig.SlaveStartFilterBank=13;
    HAL_CAN_ConfigFilter(hcan, &sFilterConfig);
    HAL_CAN_ActivateNotification(hcan, CAN_IT_RX_FIFO0_MSG_PENDING);  
    HAL_CAN_Start(hcan);
}


void CAN_SEND( CAN_HandleTypeDef *hcan,uint32_t id,uint8_t data[8])
{
	CAN_TxHeaderTypeDef Tx;
	Tx.StdId = id;               
    Tx.ExtId = 0x00;              
    Tx.RTR = CAN_RTR_DATA;       
    Tx.IDE = CAN_ID_STD;        
    Tx.DLC = 8;                
	uint32_t mailbox;
	HAL_CAN_AddTxMessage(hcan,&Tx,data,&mailbox);
}

/* HAL 的 FIFO0 回调只能有一个，这里按 CAN 实例分发到各模块自己的处理函数。 */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    if (hcan == &hcan1)
        Shoot_CAN_RxFifo0MsgPendingCallback(hcan);
    else if (hcan == &hcan2)
        Gimbal_CAN_RxFifo0MsgPendingCallback(hcan);
}
