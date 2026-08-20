/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32f0xx_hal.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */

/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */

/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */

/* USER CODE END EM */

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/

/* USER CODE BEGIN Private defines */
#define BUF_SIZE    (256)
#define CMD_MB_READ_INPUT_REGISTERS              (4)
#define CMD_MB_WRITE_PRESET_MULTIPLE_REGISTERS   (16)
#define PARAM_UART_SPEED 1
#define PARAM_UART_PARITY 2
#define PARAM_UART_STOP_BITS 3
#define PARAM_SENSOR_INVERSION_SENS_1 4
#define PARAM_MODBUSS_ADDRESS 5
#define PARAM_TIME_OFFSET 6
#define PARAM_SENSOR_INVERSION_SENS_2 7

#define PARAM_UART_SPEED_ADDR 5
#define PARAM_UART_PARITY_ADDR 6
#define PARAM_UART_STOP_BITS_ADDR 7
#define PARAM_SENSOR_INVERSION_SENSOR1_ADDR 8
#define PARAM_MODBUSS_ADDRESS_ADDR 9
#define PARAM_TIME_OFFSET_ADDR 10
#define PARAM_SENSOR_INVERSION_SENSOR2_ADDR 4
#define COMMAND_FACTORY_PARAMS 13
#define COMMAND_RESET_ADDR 14

#define BYTES_PER_EVENT 4
#define BYTES_PER_REGISTER 2
#define PARAM_COUNT         16      // Количество параметров
#define BYTES_PER_PARAM     4       // 32 бита = 4 байта
#define TOTAL_BYTES         (PARAM_COUNT * BYTES_PER_PARAM)  // 64 байта

#define PARAM_START_PAGE    508     // Начальная страница
#define PARAM_START_OFFSET  0       // Смещение внутри страницы
#define UART_SPEED_PARAM 1

#define UNSYNCH 0
#define SYNCHED 1

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
