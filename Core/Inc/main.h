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

void HAL_TIM_MspPostInit(TIM_HandleTypeDef *htim);

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define FT_1_Pin GPIO_PIN_0
#define FT_1_GPIO_Port GPIOA
#define ENC_IZQ_Pin GPIO_PIN_1
#define ENC_IZQ_GPIO_Port GPIOA
#define ENC_IZQ_EXTI_IRQn EXTI1_IRQn
#define RIGHT_PWM_Pin GPIO_PIN_2
#define RIGHT_PWM_GPIO_Port GPIOA
#define FT_2_Pin GPIO_PIN_3
#define FT_2_GPIO_Port GPIOA
#define CS_MPU_Pin GPIO_PIN_4
#define CS_MPU_GPIO_Port GPIOA
#define FT_3_Pin GPIO_PIN_0
#define FT_3_GPIO_Port GPIOB
#define FT_4_Pin GPIO_PIN_1
#define FT_4_GPIO_Port GPIOB
#define MTL_I1_Pin GPIO_PIN_10
#define MTL_I1_GPIO_Port GPIOB
#define MTL_L2_Pin GPIO_PIN_11
#define MTL_L2_GPIO_Port GPIOB
#define IR_4_Pin GPIO_PIN_12
#define IR_4_GPIO_Port GPIOB
#define CS_MPUB13_Pin GPIO_PIN_13
#define CS_MPUB13_GPIO_Port GPIOB
#define BOTON_Pin GPIO_PIN_14
#define BOTON_GPIO_Port GPIOB
#define BOTON_EXTI_IRQn EXTI15_10_IRQn
#define LEFT_PWM_Pin GPIO_PIN_8
#define LEFT_PWM_GPIO_Port GPIOA
#define ENC_DER_Pin GPIO_PIN_4
#define ENC_DER_GPIO_Port GPIOB
#define ENC_DER_EXTI_IRQn EXTI4_IRQn
#define IR_1_Pin GPIO_PIN_5
#define IR_1_GPIO_Port GPIOB
#define MTR_I2_Pin GPIO_PIN_6
#define MTR_I2_GPIO_Port GPIOB
#define MTR_I1_Pin GPIO_PIN_7
#define MTR_I1_GPIO_Port GPIOB
#define IR_2_Pin GPIO_PIN_8
#define IR_2_GPIO_Port GPIOB
#define IR_3_Pin GPIO_PIN_9
#define IR_3_GPIO_Port GPIOB

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
