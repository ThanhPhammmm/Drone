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
#include "i2c.h"
#include "spi.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "FreeRTOSConfig.h"
#include "FreeRTOS.h"
#include "task.h"
#include "bmi088.h"
#include "bmi088_port.h"
#include "bmi088_task.h"
#include "qmc5883_task.h"
#include "app.h"
#include "attitude_estimator_task.h"
#include "attitude_controller_task.h"
#include "rate_controller_task.h"
#include "magbaro_task.h"
#include "altitude_estimator_task.h"
#include "altitude_controller_task.h"
#include "position_estimator_task.h"
#include "position_controller_task.h"
#include "rc_task.h"
#include "nrf24.h"
#include "debug_task.h"
#include "bmp388.h"
#include "rangeflow_task.h"
#include "gps_task.h"
#include "safety.h"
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

extern BMI088_Handle_t bmi088;
TaskHandle_t imuTaskHandle;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName){
    (void)xTask;
    (void)pcTaskName;
    Safety_Fault();	/* motors off: a stack ran over, nothing can be trusted any more */
    while(1){
        // debug stack overflow
    }
}

//void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
//{
//    if (huart == &huart1)
//    {
//
//    }
//}
void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *hspi){
    if(hspi == &hspi2){
      NRF24_DMA_Callback(hspi);
      return;
    }
    if(hspi == &PMW3901_SPI){
      PMW3901_DMA_Callback(hspi);
      return;
    }
    if(hspi != &hspi1) return;
    if(bmi088.imuTask == NULL) return;
    BMI088_DMA_Callback(hspi);
}

static void I2C_TransferDone(I2C_HandleTypeDef *hi2c){
    if(hi2c == &VL53L1X_I2C){
        VL53L1X_DMA_Callback(hi2c);
        return;
    }
    if(hi2c != &hi2c2) return;
    if(hi2c->Devaddress == QMC5883_I2C_ADDR) QMC5883_DMA_Callback(hi2c);
    else if(hi2c->Devaddress == bmp388.addr) BMP388_DMA_Callback(hi2c);
}

void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef *hi2c){
    I2C_TransferDone(hi2c);
}

void HAL_I2C_MemTxCpltCallback(I2C_HandleTypeDef *hi2c){
    I2C_TransferDone(hi2c);
}

void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *hi2c){
    I2C_TransferDone(hi2c);
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin){

  if(GPIO_Pin == NRF24_IRQ_PIN){
      NRF24_IRQ_Handler();
      return;
  }

  if(GPIO_Pin == BMP388_INT_PIN){
      BMP388_IRQ_Handler();
      return;
  }

  if(GPIO_Pin == VL53L1X_INT_PIN){
      VL53L1X_IRQ_Handler();
      return;
  }

  if(bmi088.imuTask == NULL) return;

  BaseType_t hpw = pdFALSE;

	if(GPIO_Pin == BMI088_GYRO_INT_Pin){
		bmi088.gyroIrqCycles = DWT->CYCCNT;
		if(bmi088.gyroReady == false){
			bmi088.gyroReady = true;
			vTaskNotifyGiveFromISR(bmi088.imuTask, &hpw);
		}
	}
    if(GPIO_Pin == BMI088_ACCEL_INT_Pin){
    	bmi088.accelIrqCycles = DWT->CYCCNT;
    	if(bmi088.accelReady == false){
			bmi088.accelReady = true;
			vTaskNotifyGiveFromISR(bmi088.imuTask, &hpw);
    	}
    }
    portYIELD_FROM_ISR(hpw);
}

void DWT_Init(void){
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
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
  DWT_Init();
  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_SPI1_Init();
  MX_I2C2_Init();
  MX_SPI2_Init();
  MX_SPI3_Init();
  MX_TIM1_Init();
  MX_I2C1_Init();
  MX_USART1_UART_Init();
  /* USER CODE BEGIN 2 */
  MotorOutput_Init();
  //ESC_Calibrate(); /* Dont know why it hangs */
  App_Init();

	xTaskCreate(IMUTask, "IMU", STACK_IMU, NULL, TASK_PRIO_IMU, &imuTaskHandle);
	xTaskCreate(AttitudeEstimatorTask, "ATTEST", STACK_ATT_ESTIMATOR, NULL, TASK_PRIO_ATT_ESTIMATOR, NULL);
	xTaskCreate(AttitudeControllerTask, "ATTCTRL", STACK_ATTITUDE_CTRL, NULL, TASK_PRIO_ATT_CTRL, NULL);
	xTaskCreate(RateControllerTask, "RATECTRL", STACK_RATE, NULL, TASK_PRIO_RATE, NULL);
	xTaskCreate(AltitudeEstimatorTask, "ALTEST", STACK_ALT_ESTIMATOR, NULL, TASK_PRIO_ALT_ESTIMATOR, NULL);
	xTaskCreate(AltitudeControllerTask, "ALTCTRL", STACK_ALT_CTRL, NULL, TASK_PRIO_ALT_CTRL, NULL);
  xTaskCreate(PositionEstimatorTask, "POSEST", STACK_POS_ESTIMATOR, NULL, TASK_PRIO_POS_ESTIMATOR, NULL);
	xTaskCreate(PositionControllerTask, "POSCTRL", STACK_POS_CTRL, NULL, TASK_PRIO_POS_CTRL, NULL);
	//xTaskCreate(MagTask, "MAG", STACK_MAG, NULL, TASK_PRIO_MAG, NULL);
	xTaskCreate(MagBaroTask, "MAGBARO", STACK_MAGBARO, NULL, TASK_PRIO_MAGBARO, NULL);
	xTaskCreate(RCTask, "RC", STACK_RC, NULL, TASK_PRIO_RC, NULL);
	xTaskCreate(RangeFlowTask, "RANGEFLOW", STACK_RANGEFLOW, NULL, TASK_PRIO_RANGEFLOW, NULL);
  xTaskCreate(GpsTask, "GPS", STACK_GPS, NULL, TASK_PRIO_GPS, NULL);
#if DEBUG_PRINT
	xTaskCreate(DebugTask, "DEBUG", STACK_DEBUG, NULL, TASK_PRIO_DEBUG, NULL);
#endif
	vTaskStartScheduler();

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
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
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 25;
  RCC_OscInitStruct.PLL.PLLN = 200;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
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

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_3) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM9 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM9)
  {
    HAL_IncTick();
  }
  /* USER CODE BEGIN Callback 1 */

  /* USER CODE END Callback 1 */
}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  Safety_Fault();	/* motors off: the timer would keep the last pulse */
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
