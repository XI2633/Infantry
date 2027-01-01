#ifndef CAN_INIT_H
#define CAN_INIT_H

#include "main.h"

void CAN_INIT(CAN_HandleTypeDef *hcan);
void CAN_SEND(CAN_HandleTypeDef *hcan,uint32_t id,uint8_t data[8]);

#endif 