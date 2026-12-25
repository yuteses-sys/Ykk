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

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define EC11_KEY_Pin GPIO_PIN_2
#define EC11_KEY_GPIO_Port GPIOE
#define KEY_FUNC_Pin GPIO_PIN_3
#define KEY_FUNC_GPIO_Port GPIOE
#define INA226_ALERT_Pin GPIO_PIN_5
#define INA226_ALERT_GPIO_Port GPIOE
#define INA226_ALERT_EXTI_IRQn EXTI9_5_IRQn
#define IMU_INT_Pin GPIO_PIN_6
#define IMU_INT_GPIO_Port GPIOE
#define IMU_INT_EXTI_IRQn EXTI9_5_IRQn
#define MOTOR_ENC_A_Pin GPIO_PIN_0
#define MOTOR_ENC_A_GPIO_Port GPIOA
#define MOTOR_ENC_B_Pin GPIO_PIN_1
#define MOTOR_ENC_B_GPIO_Port GPIOA
#define KEY_1_Pin GPIO_PIN_2
#define KEY_1_GPIO_Port GPIOA
#define KEY_2_Pin GPIO_PIN_3
#define KEY_2_GPIO_Port GPIOA
#define TFT_SCK_Pin GPIO_PIN_5
#define TFT_SCK_GPIO_Port GPIOA
#define TFT_MOSI_Pin GPIO_PIN_7
#define TFT_MOSI_GPIO_Port GPIOA
#define MOTOR_RPWM_Pin GPIO_PIN_9
#define MOTOR_RPWM_GPIO_Port GPIOE
#define MOTOR_LPWM_Pin GPIO_PIN_11
#define MOTOR_LPWM_GPIO_Port GPIOE
#define FLASH_CS_Pin GPIO_PIN_12
#define FLASH_CS_GPIO_Port GPIOB
#define FLASH_SCK_Pin GPIO_PIN_13
#define FLASH_SCK_GPIO_Port GPIOB
#define FLASH_MISO_Pin GPIO_PIN_14
#define FLASH_MISO_GPIO_Port GPIOB
#define FLASH_MOSI_Pin GPIO_PIN_15
#define FLASH_MOSI_GPIO_Port GPIOB
#define RS485_TX_Pin GPIO_PIN_8
#define RS485_TX_GPIO_Port GPIOD
#define RS485_RX_Pin GPIO_PIN_9
#define RS485_RX_GPIO_Port GPIOD
#define RS485_DIR_Pin GPIO_PIN_10
#define RS485_DIR_GPIO_Port GPIOD
#define LED_RUN_Pin GPIO_PIN_12
#define LED_RUN_GPIO_Port GPIOD
#define LED_WARN_Pin GPIO_PIN_13
#define LED_WARN_GPIO_Port GPIOD
#define LED_FAULT_Pin GPIO_PIN_14
#define LED_FAULT_GPIO_Port GPIOD
#define BUZZER_CTRL_Pin GPIO_PIN_15
#define BUZZER_CTRL_GPIO_Port GPIOD
#define TFT_CS_Pin GPIO_PIN_6
#define TFT_CS_GPIO_Port GPIOC
#define TFT_DC_Pin GPIO_PIN_7
#define TFT_DC_GPIO_Port GPIOC
#define TFT_RST_Pin GPIO_PIN_8
#define TFT_RST_GPIO_Port GPIOC
#define DEBUG_TX_Pin GPIO_PIN_9
#define DEBUG_TX_GPIO_Port GPIOA
#define DEBUG_RX_Pin GPIO_PIN_10
#define DEBUG_RX_GPIO_Port GPIOA
#define TEMP_MOTOR_DQ_Pin GPIO_PIN_0
#define TEMP_MOTOR_DQ_GPIO_Port GPIOD
#define TEMP_DRIVER_DQ_Pin GPIO_PIN_1
#define TEMP_DRIVER_DQ_GPIO_Port GPIOD
#define MOTOR_R_EN_Pin GPIO_PIN_2
#define MOTOR_R_EN_GPIO_Port GPIOD
#define MOTOR_L_EN_Pin GPIO_PIN_3
#define MOTOR_L_EN_GPIO_Port GPIOD
#define SENSOR_I2C_SCL_Pin GPIO_PIN_8
#define SENSOR_I2C_SCL_GPIO_Port GPIOB
#define SENSOR_I2C_SDA_Pin GPIO_PIN_9
#define SENSOR_I2C_SDA_GPIO_Port GPIOB
#define EC11_A_Pin GPIO_PIN_0
#define EC11_A_GPIO_Port GPIOE
#define EC11_B_Pin GPIO_PIN_1
#define EC11_B_GPIO_Port GPIOE

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
