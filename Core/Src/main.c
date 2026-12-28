/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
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
#include "main.h"
#include "dma.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "ibus.h"
#include "rc_mapping.h"
#include "ibus_sens_uart.h"
#include "adc.h"
#include "gy91.h"
#include "sensors.h"
#include "actuators.h"
#include "autopilot.h"
#include "w25q16.h"
#include "orientation_emulator.h"
#include "bridge_uart.h"
#include "bridge_mavlink.h"
#include "bench_simulator.h"
#include "bridge_protocol.h"
#include "sd_logger.h"
#include "blackbox.h"
#include "sd_backup.h"
#include "fishing_journal.h"
#include "sd_disk.h"
#include "autopilot_state.h"
#include "safety_watchdog.h"
#include "bno086.h"

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
static BridgeProtocol bridge_protocol;
static SDLogger sd_logger;
static BlackBox black_box;
static SDBackup sd_backup;
static FishingJournal fishing_journal;
static uint8_t bridge_reply[BRIDGE_FRAME_MAX];

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/* The same complete control pass runs during SD waits. Only the outer
   loop may enter FatFs. Never pet the watchdog for storage work alone. */
void SD_ServiceControl(void)
{
    if(AP_SettingsValid(&autopilot.settings))
        IBUS_SetFailsafeChannel((uint8_t)autopilot.settings.ibus_fs_channel,
            (uint16_t)autopilot.settings.ibus_fs_value,(uint16_t)autopilot.settings.ibus_fs_tolerance);
    IBUS_Process();
    RcFrame radio_frame;
    IBUS_GetSnapshot(&radio_frame);
    const uint16_t *channels=radio_frame.channels;
    RC_UpdateFrame(&rc_state, &rc_config, &radio_frame, HAL_GetTick());
    Sensors_Process();
    Autopilot_PublishPower(&autopilot,&autopilot_state.power,HAL_GetTick());
    OrientationEmulator_Process(&bno086_emulator, HAL_GetTick());
    if (!bench_simulator_enabled && !bno086_emulator.enabled) BNO086_Process();
    BenchSimulator_Process(&autopilot, HAL_GetTick());
    actuator_state.esc_blocked = ActuatorPWM_PollMotorBlock();
    uint32_t control_ms=HAL_GetTick();
    int recording=!bench_simulator_enabled && !bno086_emulator.enabled;
    if(recording)
        BlackBox_Before(&black_box,&autopilot,&actuator_state,&actuator_config,&rc_state,channels,control_ms);
    else BlackBox_Pause(&black_box,control_ms);
    if (!bench_simulator_enabled) {
        Autopilot_Update(&autopilot, &actuator_state, &actuator_config, &rc_state, channels,
                         rc_state.frame_valid, &autopilot_state.gps, &orientation_data, control_ms);
        if(recording)
            SDLogger_Capture(&sd_logger,&bridge_protocol.log,&autopilot,&autopilot_state.gps,
                             &orientation_data,&autopilot_state.power,control_ms);
    }
    if (bench_simulator_enabled) {
        Autopilot_UpdateIndicators(&autopilot, &rc_state,
                                  rc_state.frame_valid, HAL_GetTick());
        ActuatorState parked = actuator_state;
        parked.motor_us = actuator_config.center_us;
        parked.rudder_us = actuator_config.center_us;
        parked.hopper_us = 0; /* Never replay an old servo position on the bench. */
        ActuatorPWM_Write(&parked);
    } else ActuatorPWM_Write(&actuator_state);
    HAL_GPIO_WritePin(Headlight_GPIO_Port, Headlight_Pin, rc_state.headlight_on ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(MarkerLights_GPIO_Port, MarkerLights_Pin, autopilot.marker_on ? GPIO_PIN_SET : GPIO_PIN_RESET);
    SENS_Process();
    if(recording) {
        /* Preload commands after the final direction interlock, not feedback
           from the propeller or servos. No storage I/O in this callback. */
        BBXPwm applied={(uint16_t)TIM3->CCR1,(uint16_t)TIM3->CCR2,(uint16_t)TIM3->CCR3};
        BlackBox_After(&black_box,&autopilot,&actuator_state,&actuator_config,&rc_state,channels,
                       &autopilot_state.gps,&orientation_data,&autopilot_state.power,applied);
    }
    bridge_protocol.fish.active=black_box.sink.recording || autopilot.command_status.target_active;
    FishingJournal_Capture(&fishing_journal,&bridge_protocol.fish,&autopilot,
                           &autopilot_state.gps,control_ms,recording);
    if (!OBP_USE_BNO086 && !bench_simulator_enabled && !bno086_emulator.enabled) GY91_Process();
    SENS_Process();
    if (!bench_simulator_enabled) W25Q16_Process(&autopilot, HAL_GetTick());
    SENS_Process();
    BridgeUART_Process();
    BridgeMavlink_Process(&autopilot_state.gps, HAL_GetTick());
    uint8_t bridge_byte;
    for(unsigned budget=0;budget<32 && BridgeUART_Read(&bridge_byte);++budget) {
        const uint8_t *message;
        uint32_t now=HAL_GetTick();
        size_t length=BridgeMavlink_Feed(bridge_byte,now,&message);
        if(!length) continue;
        /* Reassembly is atomic: an incomplete transfer never reaches commands. */
        bridge_protocol.length=0;
        bridge_protocol.dropping=0;
        for(size_t i=0;i<length;++i) {
            size_t reply_length=BridgeProtocol_Feed(&bridge_protocol,message[i],&autopilot,
                &autopilot_state.gps,&orientation_data,now,bridge_reply);
            if(reply_length) BridgeMavlink_Reply(bridge_reply,reply_length);
        }
    }
    SENS_Process();
    SafetyWatchdog_Complete();
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_USART2_UART_Init();
  MX_USART3_UART_Init();
  MX_USART1_UART_Init();
  MX_ADC1_Init();
  /* USER CODE BEGIN 2 */
  ActuatorPWM_Init();
  if (OBP_USE_BNO086) BNO086_Init(); else GY91_Init();
  Sensors_Init();
  Autopilot_Init(&autopilot, NULL, HAL_GetTick());
  W25Q16_Init(&autopilot);
  BridgeUART_Init();
  if (IBUS_Init() != HAL_OK)
  {
    Error_Handler();
  }
  if (SENS_Init() != HAL_OK)
  {
    Error_Handler();
  }
  SafetyWatchdog_Init();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    SD_ServiceControl();
    if(!bench_simulator_enabled && !bno086_emulator.enabled)
        SDLogger_Process(&sd_logger,&bridge_protocol.log,HAL_GetTick());
    if(sd_logger.started) {
        BBX_Process(&black_box.sink,bridge_protocol.log.media_id,HAL_GetTick());
        SDBackup_Process(&sd_backup,&sd_logger,&bridge_protocol.log,&black_box.sink,
                         &bridge_protocol.backup,HAL_GetTick());
        /* Share the mounted card in the outer loop only. Defer event reads
           to telemetry, BBX writes and existing download requests. */
        FishingJournal_Process(&fishing_journal,&bridge_protocol.fish,&bridge_protocol.log,
            !sd_logger.count && !black_box.sink.used &&
            bridge_protocol.log.phase!=LOG_REQUESTED && bridge_protocol.backup.phase!=LOG_REQUESTED);
    }
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  SafetyWatchdog_Fault();
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
