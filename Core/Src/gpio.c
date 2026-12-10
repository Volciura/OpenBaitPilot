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
  __HAL_RCC_GPIOE_CLK_ENABLE();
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

}

/* USER CODE BEGIN 2 */

/* USER CODE END 2 */
