/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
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
#include "stm32f4xx_hal.h"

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

void HAL_TIM_MspPostInit(TIM_HandleTypeDef *htim);

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define LED_Pin GPIO_PIN_13
#define LED_GPIO_Port GPIOC
#define pulse1_Pin GPIO_PIN_0
#define pulse1_GPIO_Port GPIOA
#define dir1_Pin GPIO_PIN_1
#define dir1_GPIO_Port GPIOA
#define pulse2_Pin GPIO_PIN_2
#define pulse2_GPIO_Port GPIOA
#define dir2_Pin GPIO_PIN_3
#define dir2_GPIO_Port GPIOA
#define pulse3_Pin GPIO_PIN_4
#define pulse3_GPIO_Port GPIOA
#define dir3_Pin GPIO_PIN_5
#define dir3_GPIO_Port GPIOA
#define DETECT_Pin GPIO_PIN_12
#define DETECT_GPIO_Port GPIOB
#define DETECT_EXTI_IRQn EXTI15_10_IRQn
#define Motor_Enable_Pin GPIO_PIN_13
#define Motor_Enable_GPIO_Port GPIOB
#define enable_Pin GPIO_PIN_15
#define enable_GPIO_Port GPIOA
#define dir6_Pin GPIO_PIN_3
#define dir6_GPIO_Port GPIOB
#define pulse6_Pin GPIO_PIN_4
#define pulse6_GPIO_Port GPIOB
#define dir5_Pin GPIO_PIN_5
#define dir5_GPIO_Port GPIOB
#define pulse5_Pin GPIO_PIN_6
#define pulse5_GPIO_Port GPIOB
#define dir4_Pin GPIO_PIN_7
#define dir4_GPIO_Port GPIOB
#define pulse4_Pin GPIO_PIN_8
#define pulse4_GPIO_Port GPIOB

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
