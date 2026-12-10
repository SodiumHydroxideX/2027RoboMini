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
	.stack_size = 256 * 4,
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
	/* Infinite loop */
	for (;;)
	{
		HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_5);
		osDelay(1000);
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
	/* Infinite loop */
	for (;;)
	{
		UART_DMA_ProcessData();
		osDelay(1);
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
	uint32_t last_report = 0U;

	/* Infinite loop */
	for (;;)
	{
		/* 循环 DMA 靠轮询推进读指针，必须高频调用。
		 * 256 字节缓冲在 100 Hz x 16 字节下约 160 ms 就被覆盖一圈。 */
		CYZ_UART_DMA_Process();

		if ((osKernelGetTickCount() - last_report) >= 1000U)
		{
			last_report = osKernelGetTickCount();

			if (CYZ_HasTelemetry())
			{
				char msg[64];
				char angle_buf[16];
				char gyro_buf[16];

				/* newlib-nano 未链接 _printf_float，%f 不会输出，改用库自带的 ftoa */
				ftoa(CYZ_GetAngleDeg(), angle_buf, sizeof(angle_buf), 2);
				ftoa(CYZ_GetGyroDps(), gyro_buf, sizeof(gyro_buf), 2);
				snprintf(msg, sizeof(msg), "Angle:%s dps:%s\r\n", angle_buf, gyro_buf);
				UART_DMA_QueueString(msg);
			}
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
