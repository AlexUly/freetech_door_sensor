/*
 * adc.h
 *
 *  Created on: 23 oct 2024 г.
 *      Author: A.Kolpakov
 */

#ifndef _CRC_H_
#define _CRC_H_

#include "stm32f0xx_hal.h"

uint16_t Get_CRC(const uint8_t *mas, uint16_t NBytes);

extern uint16_t CRC_GetCrc16(uint8_t *buf,
		              uint16_t bufsize);

#endif /* _CRC_H_ */
