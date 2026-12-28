/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    gpio.c
  * @brief   This file provides code for the configuration
  *          of all used GPIO pins.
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

/* Includes ------------------------------------------------------------------*/
#include "gpio.h"

/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/*----------------------------------------------------------------------------*/
/* Configure GPIO                                                             */
/*----------------------------------------------------------------------------*/
/* USER CODE BEGIN 1 */

/* USER CODE END 1 */

/** Configure pins as
        * Analog
        * Input
        * Output
        * EVENT_OUT
        * EXTI
*/
void MX_GPIO_Init(void)
{

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOE_CLK_ENABLE();

  /* P7 Nano: preload outputs before enabling their drivers. PC7 is C3 TX. */
  HAL_GPIO_WritePin(S3_NCS_GPIO_Port, S3_NCS_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(Headlight_GPIO_Port, Headlight_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(MarkerLights_GPIO_Port, MarkerLights_Pin, GPIO_PIN_RESET);
  GPIO_InitTypeDef lights = {0};
  lights.Pin = Headlight_Pin;
  lights.Mode = GPIO_MODE_OUTPUT_PP;
  lights.Pull = GPIO_NOPULL;
  lights.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(Headlight_GPIO_Port, &lights);
  lights.Pin = MarkerLights_Pin;
  HAL_GPIO_Init(MarkerLights_GPIO_Port, &lights);

  /* Optional JS3 stays deselected. No SPI2 clocks or transfers until the
     LiDAR interface is implemented. R9/R10 also bias NCS/READY at reset. */
  GPIO_InitTypeDef s3 = {0};
  s3.Pin = S3_NCS_Pin;
  s3.Mode = GPIO_MODE_OUTPUT_PP;
  s3.Pull = GPIO_NOPULL;
  s3.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(S3_NCS_GPIO_Port, &s3);
  s3.Pin = S3_CLK_Pin | S3_MISO_Pin | S3_MOSI_Pin;
  s3.Mode = GPIO_MODE_ANALOG;
  HAL_GPIO_Init(GPIOB, &s3);
  s3.Pin = S3_READY_Pin;
  s3.Mode = GPIO_MODE_INPUT;
  s3.Pull = GPIO_PULLDOWN;
  HAL_GPIO_Init(S3_READY_GPIO_Port, &s3);

}

/* USER CODE BEGIN 2 */

/* USER CODE END 2 */
