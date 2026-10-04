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
#include "stm32f1xx_hal.h"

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
#define LORA_RST_Pin GPIO_PIN_1
#define LORA_RST_GPIO_Port GPIOA
#define STM_TX_LORA_RX_Pin GPIO_PIN_2
#define STM_TX_LORA_RX_GPIO_Port GPIOA
#define STM_RX_LORA_TX_Pin GPIO_PIN_3
#define STM_RX_LORA_TX_GPIO_Port GPIOA
#define NMOS2_Pin GPIO_PIN_5
#define NMOS2_GPIO_Port GPIOA
#define NMOS1_Pin GPIO_PIN_6
#define NMOS1_GPIO_Port GPIOA
#define ETH_nRST_Pin GPIO_PIN_2
#define ETH_nRST_GPIO_Port GPIOB
#define ETH_TX_Pin GPIO_PIN_10
#define ETH_TX_GPIO_Port GPIOB
#define ETH_RX_Pin GPIO_PIN_11
#define ETH_RX_GPIO_Port GPIOB
#define RADIO_nCS_Pin GPIO_PIN_12
#define RADIO_nCS_GPIO_Port GPIOB
#define RADIO_nRST_Pin GPIO_PIN_8
#define RADIO_nRST_GPIO_Port GPIOA
#define USB_DETECT_Pin GPIO_PIN_10
#define USB_DETECT_GPIO_Port GPIOA
#define RADIO_SCK_Pin GPIO_PIN_3
#define RADIO_SCK_GPIO_Port GPIOB
#define RADIO_MISO_Pin GPIO_PIN_4
#define RADIO_MISO_GPIO_Port GPIOB
#define RADIO_MOSI_Pin GPIO_PIN_5
#define RADIO_MOSI_GPIO_Port GPIOB

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
