/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * File Name          : freertos.c
 * Description        : Code for freertos applications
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
#include "FreeRTOS.h"
#include "cmsis_os.h"
#include "main.h"
#include "task.h"


/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "CY-Z.h"
#include "cmd.h"
#include "chassis.h"
#include "oled.h"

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
/* USER CODE BEGIN Variables */
static GyroSample latest_gyro;

/* USER CODE END Variables */
/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
	.name = "defaultTask",
	.stack_size = 256 * 4,
	.priority = (osPriority_t)osPriorityNormal,
};
/* Definitions for UartCMDTask */
osThreadId_t UartCMDTaskHandle;
const osThreadAttr_t UartCMDTask_attributes = {
	.name = "UartCMDTask",
#ifdef ROBOMINI_OTA
	.stack_size = 1024 * 4,
#else
	.stack_size = 256 * 4,
#endif
	.priority = (osPriority_t)osPriorityLow,
};
/* Definitions for GyroTask */
osThreadId_t GyroTaskHandle;
const osThreadAttr_t GyroTask_attributes = {
	.name = "GyroTask",
	.stack_size = 256 * 4,
	.priority = (osPriority_t)osPriorityLow,
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

/* USER CODE END FunctionPrototypes */

void StartDefaultTask(void *argument);
void StartUartCMDTask(void *argument);
void StartGyroTask(void *argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/**
 * @brief  FreeRTOS initialization
 * @param  None
 * @retval None
 */
void MX_FREERTOS_Init(void)
{
	/* USER CODE BEGIN Init */

	/* USER CODE END Init */

	/* USER CODE BEGIN RTOS_MUTEX */
	/* add mutexes, ... */
	/* USER CODE END RTOS_MUTEX */

	/* USER CODE BEGIN RTOS_SEMAPHORES */
	/* add semaphores, ... */
	/* USER CODE END RTOS_SEMAPHORES */

	/* USER CODE BEGIN RTOS_TIMERS */
	/* start timers, add new ones, ... */
	/* USER CODE END RTOS_TIMERS */

	/* USER CODE BEGIN RTOS_QUEUES */
	/* add queues, ... */
	/* USER CODE END RTOS_QUEUES */

	/* Create the thread(s) */
	/* creation of defaultTask */
	defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);

	/* creation of UartCMDTask */
	UartCMDTaskHandle = osThreadNew(StartUartCMDTask, NULL, &UartCMDTask_attributes);

	/* creation of GyroTask */
	GyroTaskHandle = osThreadNew(StartGyroTask, NULL, &GyroTask_attributes);

	/* USER CODE BEGIN RTOS_THREADS */
	/* add threads, ... */
	/* USER CODE END RTOS_THREADS */

	/* USER CODE BEGIN RTOS_EVENTS */
	/* add events, ... */
	/* USER CODE END RTOS_EVENTS */
}

/* USER CODE BEGIN Header_StartDefaultTask */
/**
 * @brief  Function implementing the defaultTask thread.
 * @param  argument: Not used
 * @retval None
 */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void *argument)
{
	/* USER CODE BEGIN StartDefaultTask */
	HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_5);
	uint32_t last_blink = osKernelGetTickCount();
	Oled_Init();
	for (;;)
	{
		uint32_t now = osKernelGetTickCount();
		if (now - last_blink >= 1000U)
		{
			last_blink = now;
			HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_5);
		}
		Oled_Update();
		osDelay(50);
	}
	/* USER CODE END StartDefaultTask */
}

/* USER CODE BEGIN Header_StartUartCMDTask */
/**
 * @brief Function implementing the UartCMDTask thread.
 * @param argument: Not used
 * @retval None
 */
/* USER CODE END Header_StartUartCMDTask */
void StartUartCMDTask(void *argument)
{
	/* USER CODE BEGIN StartUartCMDTask */
	/* One owner for commands, controller and PWM. Keep OLED transfers below it. */
	vTaskPrioritySet(NULL, osPriorityAboveNormal);
	TickType_t wake = xTaskGetTickCount();
	for (;;)
	{
		taskENTER_CRITICAL();
		GyroSample sample = latest_gyro;
		taskEXIT_CRITICAL();
		Chassis_Poll(sample);
		UART_DMA_ProcessData();
		vTaskDelayUntil(&wake, pdMS_TO_TICKS(1));
	}
	/* USER CODE END StartUartCMDTask */
}

/* USER CODE BEGIN Header_StartGyroTask */
/**
 * @brief Function implementing the GyroTask thread.
 * @param argument: Not used
 * @retval None
 */
/* USER CODE END Header_StartGyroTask */
void StartGyroTask(void *argument)
{
	/* USER CODE BEGIN StartGyroTask */
	uint16_t sequence = 0;
	bool received = false;

	/* Infinite loop */
	for (;;)
	{
		/* 循环 DMA 靠轮询推进读指针，必须高频调用。
		 * 256 字节缓冲在 100 Hz x 16 字节下约 160 ms 就被覆盖一圈。 */
		CYZ_UART_DMA_Process();
		if (CYZ_HasTelemetry() && (!received || CYZ_GetSequence() != sequence))
		{
			sequence = CYZ_GetSequence();
			received = true;
			float angle = CYZ_GetAngleDeg(), rate = CYZ_GetGyroDps();
			/* Reject non-finite or out-of-range samples before heading control. */
			bool valid = angle >= -10000000 && angle <= 10000000 && rate >= -10000 && rate <= 10000;
			taskENTER_CRITICAL();
			latest_gyro = (GyroSample){HAL_GetTick(), angle, rate, valid};
			taskEXIT_CRITICAL();
		}

		osDelay(2);
	}
	/* USER CODE END StartGyroTask */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* 栈溢出钩子：需要 configCHECK_FOR_STACK_OVERFLOW >= 1。
 * 命中断点后可在调试器里查看 g_stack_overflow_task 定位是哪个任务。 */
volatile char *g_stack_overflow_task = NULL;

void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName)
{
	(void)xTask;
	g_stack_overflow_task = pcTaskName;

	taskDISABLE_INTERRUPTS();
	for (;;)
	{
	}
}

/* USER CODE END Application */
