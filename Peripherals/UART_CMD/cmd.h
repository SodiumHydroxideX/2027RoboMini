/*
    用法：
	在while循环中：
	    UART_DMA_ProcessData();
    在main.c中:
    中断回调函数：
	void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
	{
	    UART_DMA_RxCpltCallback(huart);
	}


	void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
	{
	    UART_DMA_TxCpltCallback(huart);
	}


	void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
	{
	    UART_DMA_ErrorCallback(huart);
	}
    命令注册：
    void cmd_laser_handler(int argc, char *argv[])
    {
	if (argc < 2) {//如果参数不够
	    UART_DMA_SendString("Usage: laser [on|off|toggle]\r\n");//返回所需参数
	    return;
	}
	//判断第一个参数
	if (strcmp(argv[1], "on") == 0) {
	    Laser_ON();
	    UART_DMA_SendString("Laser turned ON\r\n");
	} else if (strcmp(argv[1], "off") == 0) {
	    Laser_OFF();
	    UART_DMA_SendString("Laser turned OFF\r\n");
	} else if (strcmp(argv[1], "toggle") == 0) {
	    Laser_Toggle();
	    UART_DMA_SendString("Laser toggled\r\n");
	} else {
	    UART_DMA_SendString("Invalid parameter. Use 'on','off' or 'toggle'\r\n");
	}
    }
*/

#ifndef __UART_DMA_H
#define __UART_DMA_H

/* Includes */
#include "main.h"
#include "usart.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdbool.h>

extern bool display_rpm;
/* Configuration macros - easy to port to different hardware */
#define UART_DMA_HANDLE huart2

/* Buffer sizes */
#define UART_RX_BUFFER_SIZE 256
#define UART_TX_BUFFER_SIZE 256
#define UART_CMD_BUFFER_SIZE 64
#define UART_MAX_PARAMS 8
#define UART_MAX_COMMANDS 16

/* Command termination characters */
#define UART_CMD_TERMINATOR_CR 0x0D
#define UART_CMD_TERMINATOR_LF 0x0A
#define UART_CMD_TERMINATOR_NULL 0x00

#define UART_TX_QUEUE_SIZE 8	    /* 发送队列深度 */
#define UART_TX_MAX_PACKET_SIZE 128 /* 最大单包大小 */

/* Command structure */
typedef struct
{
	char cmd_name[16];
	void (*cmd_handler)(int argc, char *argv[]);
	char *cmd_description;
} UART_CommandTypeDef;

typedef struct
{
	uint8_t data[UART_TX_MAX_PACKET_SIZE];
	uint16_t length;
	uint8_t in_use;
} UART_TxPacketTypeDef;

/* UART status structure */
typedef struct
{
	uint8_t rx_buffer[UART_RX_BUFFER_SIZE];
	uint8_t tx_buffer[UART_TX_BUFFER_SIZE];
	uint8_t cmd_buffer[UART_CMD_BUFFER_SIZE];
	uint16_t rx_index;
	uint16_t cmd_index;
	uint8_t cmd_ready;
	UART_CommandTypeDef commands[UART_MAX_COMMANDS];
	uint8_t cmd_count;
	uint8_t tx_busy;
} UART_DMA_HandleTypeDef;

/* Function prototypes */
void UART_DMA_Init(UART_HandleTypeDef *huart);
void UART_DMA_StartReceive(void);
void UART_DMA_SendData(uint8_t *data, uint16_t length);
void UART_DMA_SendString(char *str);
void UART_DMA_ProcessData(void);
void UART_DMA_RegisterCommand(char *name, void (*handler)(int, char **), char *desc);
void UART_DMA_PrintHelp(void);
uint8_t UART_DMA_IsTxBusy(void);
void UART_DMA_RxCpltCallback(UART_HandleTypeDef *huart);
void UART_DMA_TxCpltCallback(UART_HandleTypeDef *huart);
void UART_DMA_ErrorCallback(UART_HandleTypeDef *huart);
uint8_t UART_DMA_QueueString(char *str);
uint8_t UART_DMA_QueueData(uint8_t *data, uint16_t length);
void UART_DMA_ProcessTxQueue(void);
uint8_t UART_DMA_GetQueueStatus(void);

void System_Init(void);

/**
 * @brief  Lightweight float-to-string (NO malloc, NO printf_float needed)
 * @param  value: float value to convert
 * @param  buf: output buffer (caller-provided, stack-safe)
 * @param  bufsize: size of output buffer (>= decimals + 4 recommended)
 * @param  decimals: decimal places
 * @return pointer to buf
 */
char *ftoa(float value, char *buf, int bufsize, int decimals);


#endif /* __UART_DMA_H__ */