/* USER CODE BEGIN Header */
/* Firmware version: 03-11-38 | 2026-11-03 11:38 Asia/Shanghai */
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
#include "adc.h"
#include "dma.h"
#include "spi.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "board_io.h"
#include "motor_runtime.h"
#include "current_loop.h"
#include "board_config.h"
#include "telemetry.h"
#include "command.h"
#include "diag_trace.h"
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

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
#if BOARD_DQ_VECTOR_DIAGNOSTIC
/* 仅无输出准备阶段调用；选择手势永不交给runtime的启动手势。 */
static uint16_t select_adc_phase(void)
{
    static const char notice[]="FW1," BOARD_FIRMWARE_VERSION ",SELECT_PA12_SHORT_LOW225_LONG800MS_HIGH250_RELEASE\r\n";
    bool sent=false, raw=(GPIOA->IDR & GPIO_PIN_12)==0u;
    uint32_t changed=HAL_GetTick(), pressed_at=0u;
    unsigned stage=0u;
    for (;;) {
        uint32_t now=HAL_GetTick();
        (void)command_poll(board_get_time_us()); /* STOP保持可响应，不返回启动资格。 */
        if(!sent && !board_serial_is_busy())sent=board_start_serial_write(notice,sizeof(notice)-1u);
        bool down=(GPIOA->IDR & GPIO_PIN_12)==0u;
        if(down!=raw){raw=down;changed=now;}
        if(now-changed<20u)continue;
        if(stage==0u && !raw)stage=1u; /* 复位时已按住必须先释放。 */
        else if(stage==1u && raw){stage=2u;pressed_at=changed;}
        else if(stage==2u && !raw)return changed-pressed_at>=800u ? 250u : 225u;
    }
}
static void wait_adc_preparation(void)
{
    uint32_t released_since=HAL_GetTick();
    while (HAL_GetTick()-released_since<200u) {
        (void)command_poll(board_get_time_us());
        if ((GPIOA->IDR & GPIO_PIN_12)==0u)released_since=HAL_GetTick();
    }
}
#endif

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
  /* 先建立 BOOT 并禁止调制，再运行生成的时钟/外设初始化。 */
  motor_runtime_init();
  command_init();
  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_ADC1_Init();
  MX_ADC2_Init();
  MX_SPI1_Init();
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */
  /* 默认Q20：初始化只准备；512点静态采零通过才提示READY，新PA12手势才运行250ms。 */
  /* 生成 init 只配置设备；board 完成校准和事件起动，仍无 PWM 使能。 */
  bool ready = board_initialize_devices();
  if (!ready) { motor_runtime_finish_boot(false); Error_Handler(); }
#if BOARD_DQ_VECTOR_DIAGNOSTIC
  diag_trace_set_adc_phase(select_adc_phase());
  /* 选择后至少稳定释放200ms再启动采样；准备期间仍处理STOP。 */
  wait_adc_preparation();
#endif
  motor_runtime_finish_boot(true); /* 首帧期限从用户选择完成后开始，仍为10ms。 */
  if (!board_start_sampling()) {
    motor_runtime_latch_fault(MOTOR_FAULT_INITIALIZATION);
  }
  command_enable_version_report();
  command_enable_local_flow();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    /* main维护按键/低频反馈/串口；默认REF的PI在PendSV，不在这个循环里。 */
    uint32_t now_us = board_get_time_us();
    motor_runtime_check_deadline(now_us);
    motor_runtime_poll_button((GPIOA->IDR & GPIO_PIN_12)==0u, now_us);
#if BOARD_DQ_CURRENT_LOOP && !BOARD_REF_CURRENT_LOOP
    current_loop_poll(); /* 先处理1kHz电流包，再进行较低频反馈计算。 */
#endif
    motor_runtime_poll_feedback();
    if (!command_poll(now_us)) {
#if BOARD_DQ_CURRENT_LOOP
        if (!current_loop_report_poll())
#endif
        {
#if !BOARD_DQ_VECTOR_DIAGNOSTIC && !BOARD_REF_CURRENT_LOOP
            telemetry_poll_status(HAL_GetTick());
#endif
        }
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
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_ADC;
  PeriphClkInit.AdcClockSelection = RCC_ADCPCLK2_DIV6;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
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
  /* 任一生成初始化失败都锁存故障，永久保持 PWM 禁止。 */
  motor_runtime_latch_fault(MOTOR_FAULT_INITIALIZATION);
  while (1) { board_disable_output(); }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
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
