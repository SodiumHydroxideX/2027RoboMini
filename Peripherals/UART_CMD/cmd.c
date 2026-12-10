#include "cmd.h"
#include "CY-Z.h"
#include <ctype.h>

/* External UART handle - defined in main.c */
extern UART_HandleTypeDef UART_DMA_HANDLE;

/* UART DMA module handle */
static UART_DMA_HandleTypeDef huart_dma = {0};

/* Private function prototypes */
static void UART_DMA_ParseCommand(char *cmd_str);
static void UART_DMA_SplitString(char *str, char *delim, char **tokens, int max_tokens);
static uint8_t UART_DMA_StringEqualsIgnoreCase(const char *a, const char *b);
static void UART_DMA_GyroCommand(int argc, char *argv[]);
static UART_TxPacketTypeDef tx_queue[UART_TX_QUEUE_SIZE];
static uint8_t tx_queue_head = 0;
static uint8_t tx_queue_tail = 0;
static uint8_t tx_queue_count = 0;

void System_Init(void)
{
	UART_DMA_Init(&UART_DMA_HANDLE);

	// Register custom commands
	UART_DMA_RegisterCommand("gyro", UART_DMA_GyroCommand, "Send gyro zero-angle command (keep stationary)");
	UART_DMA_QueueString("UART DMA Command System Ready!\r\n");
	UART_DMA_QueueString("Type 'help' for available commands.\r\n");
}

static void UART_DMA_GyroCommand(int argc, char *argv[])
{
	(void)argv;
	if (argc != 1)
	{
		UART_DMA_QueueString("Usage: gyro\r\n");
		return;
	}

	if (CYZ_ZeroAngle() != HAL_OK)
	{
		UART_DMA_QueueString("Error: Failed to send gyro zero-angle command\r\n");
		return;
	}

	UART_DMA_QueueString("Gyro zero-angle command sent\r\n");
}

static uint8_t UART_DMA_StringEqualsIgnoreCase(const char *a, const char *b)
{
	if (a == NULL || b == NULL)
	{
		return 0;
	}

	while (*a != '\0' && *b != '\0')
	{
		if (toupper((unsigned char)*a) != toupper((unsigned char)*b))
		{
			return 0;
		}
		a++;
		b++;
	}

	return ((*a == '\0') && (*b == '\0')) ? 1U : 0U;
}

/**
 * @brief  发送队列初始化
 */
static void UART_DMA_TxQueue_Init(void)
{
	for (uint8_t i = 0; i < UART_TX_QUEUE_SIZE; i++)
	{
		tx_queue[i].in_use = 0;
		tx_queue[i].length = 0;
	}
	tx_queue_head = 0;
	tx_queue_tail = 0;
	tx_queue_count = 0;
}

/**
 * @brief  Initialize UART DMA module
 */
void UART_DMA_Init(UART_HandleTypeDef *huart)
{
	/* Clear all buffers */
	memset(huart_dma.rx_buffer, 0, UART_RX_BUFFER_SIZE);
	memset(huart_dma.tx_buffer, 0, UART_TX_BUFFER_SIZE);
	memset(huart_dma.cmd_buffer, 0, UART_CMD_BUFFER_SIZE);

	/* Reset indices */
	huart_dma.rx_index = 0;
	huart_dma.cmd_index = 0;
	huart_dma.cmd_ready = 0;
	huart_dma.tx_busy = 0;
	huart_dma.cmd_count = 0;

	/* Register default help command */
	UART_DMA_RegisterCommand("help", NULL, "Show help information");
	UART_DMA_TxQueue_Init();
	/* Start receiving data */
	UART_DMA_StartReceive();
}

/**
 * @brief  Start DMA reception
 */
void UART_DMA_StartReceive(void)
{
	/* DMA 重新启动后计数器从满值开始，读指针必须归零，否则长度差会算错 */
	huart_dma.rx_index = 0;

	/* Start DMA reception in circular mode */
	if (HAL_UART_Receive_DMA(&UART_DMA_HANDLE, huart_dma.rx_buffer, UART_RX_BUFFER_SIZE) != HAL_OK)
	{
		/* Error handling - you can add your own error handler here */
	}
}

/**
 * @brief  Process received data
 * @note   Call this function in main loop to process received data
 */
void UART_DMA_ProcessData(void)
{
	uint16_t current_index = UART_RX_BUFFER_SIZE - __HAL_DMA_GET_COUNTER(UART_DMA_HANDLE.hdmarx);
	uint16_t bytes_received;

	/* Calculate received bytes since last check */
	if (current_index >= huart_dma.rx_index)
	{
		bytes_received = current_index - huart_dma.rx_index;
	}
	else
	{
		/* Handle circular buffer wrap-around */
		bytes_received = UART_RX_BUFFER_SIZE - huart_dma.rx_index + current_index;
	}

	/* Process received bytes */
	for (uint16_t i = 0; i < bytes_received; i++)
	{
		uint8_t received_char = huart_dma.rx_buffer[(huart_dma.rx_index + i) % UART_RX_BUFFER_SIZE];

		/* Check for command termination */
		if (received_char == UART_CMD_TERMINATOR_CR || received_char == UART_CMD_TERMINATOR_LF)
		{
			if (huart_dma.cmd_index > 0)
			{
				huart_dma.cmd_buffer[huart_dma.cmd_index] = UART_CMD_TERMINATOR_NULL;
				huart_dma.cmd_ready = 1;
				huart_dma.cmd_index = 0;
			}
		}
		else
		{
			/* Add character to command buffer if there's space */
			if (huart_dma.cmd_index < (UART_CMD_BUFFER_SIZE - 1))
			{
				huart_dma.cmd_buffer[huart_dma.cmd_index++] = received_char;
			}
			else
			{
				/* Buffer overflow - reset command buffer */
				huart_dma.cmd_index = 0;
				UART_DMA_QueueString("Error: Command buffer overflow\r\n");
			}
		}
	}

	/* Update rx index */
	huart_dma.rx_index = current_index;

	/* Process command if ready */
	if (huart_dma.cmd_ready)
	{
		UART_DMA_ParseCommand((char *)huart_dma.cmd_buffer);
		huart_dma.cmd_ready = 0;
		memset(huart_dma.cmd_buffer, 0, UART_CMD_BUFFER_SIZE);
	}
}

/**
 * @brief  Parse and execute command
 */
static void UART_DMA_ParseCommand(char *cmd_str)
{
	char *argv[UART_MAX_PARAMS];
	int argc = 0;
	char cmd_copy[UART_CMD_BUFFER_SIZE];
	uint8_t cmd_found = 0;

	/* Skip leading spaces */
	while (*cmd_str == ' ')
	{
		cmd_str++;
	}

	/* Check if command is not empty */
	if (strlen(cmd_str) == 0)
	{
		return;
	}

	/* Make a copy for tokenization */
	strcpy(cmd_copy, cmd_str);

	/* Split command into tokens */
	UART_DMA_SplitString(cmd_copy, " \t", argv, UART_MAX_PARAMS);

	/* Count arguments */
	for (argc = 0; argc < UART_MAX_PARAMS && argv[argc] != NULL; argc++)
		;

	if (argc == 0)
	{
		return;
	}

	/* Search for command */
	for (uint8_t i = 0; i < huart_dma.cmd_count; i++)
	{
		if (UART_DMA_StringEqualsIgnoreCase(argv[0], huart_dma.commands[i].cmd_name))
		{
			cmd_found = 1;

			/* Handle help command */
			if (UART_DMA_StringEqualsIgnoreCase(argv[0], "help"))
			{
				UART_DMA_PrintHelp();
			}
			else if (huart_dma.commands[i].cmd_handler != NULL)
			{
				/* Call command handler */
				huart_dma.commands[i].cmd_handler(argc, argv);
			}
			break;
		}
	}

	/* Command not found */
	if (!cmd_found)
	{
		char error_msg[64];
		snprintf(error_msg, sizeof(error_msg), "Error: Command '%s' not found\r\n", argv[0]);
		UART_DMA_QueueString(error_msg);
	}
}

/**
 * @brief  Split string into tokens
 */
static void UART_DMA_SplitString(char *str, char *delim, char **tokens, int max_tokens)
{
	int count = 0;
	char *token = strtok(str, delim);

	while (token != NULL && count < max_tokens)
	{
		tokens[count++] = token;
		token = strtok(NULL, delim);
	}

	/* Set remaining tokens to NULL */
	for (int i = count; i < max_tokens; i++)
	{
		tokens[i] = NULL;
	}
}

/**
 * @brief  Register a new command
 */
void UART_DMA_RegisterCommand(char *name, void (*handler)(int, char **), char *desc)
{
	if (huart_dma.cmd_count < UART_MAX_COMMANDS)
	{
		strncpy(huart_dma.commands[huart_dma.cmd_count].cmd_name, name, 15);
		huart_dma.commands[huart_dma.cmd_count].cmd_name[15] = '\0';
		huart_dma.commands[huart_dma.cmd_count].cmd_handler = handler;
		huart_dma.commands[huart_dma.cmd_count].cmd_description = desc;
		huart_dma.cmd_count++;
	}
}

/**
 * @brief  Print help information
 */
void UART_DMA_PrintHelp(void)
{
	char help_msg[128];

	UART_DMA_QueueString("\r\n=== Available Commands ===\r\n");

	for (uint8_t i = 0; i < huart_dma.cmd_count; i++)
	{
		snprintf(help_msg, sizeof(help_msg), "%-12s: %s\r\n", huart_dma.commands[i].cmd_name,
			 huart_dma.commands[i].cmd_description);
		UART_DMA_QueueString(help_msg);
	}

	UART_DMA_QueueString("==========================\r\n");
}

/**
 * @brief  Check if transmitter is busy
 */
uint8_t UART_DMA_IsTxBusy(void)
{
	return huart_dma.tx_busy;
}

/**
 * @brief  UART receive complete callback
 * @note   Call this function from HAL_UART_RxCpltCallback in main.c
 */
void UART_DMA_RxCpltCallback(UART_HandleTypeDef *huart)
{
	/* Check if this callback is for our UART */
	if (huart->Instance == UART_DMA_HANDLE.Instance)
	{
		/* Circular DMA receive continues automatically */
	}
}

/**
 * @brief  UART error callback
 * @note   Call this function from HAL_UART_ErrorCallback in main.c
 */
void UART_DMA_ErrorCallback(UART_HandleTypeDef *huart)
{
	/* Check if this callback is for our UART */
	if (huart->Instance == UART_DMA_HANDLE.Instance)
	{
		/* ORE/FE/NE 与 DMA 错误都会让 HAL 结束接收传输，必须重新挂上，
		 * 否则命令接收会永久停止。 */
		HAL_UART_DMAStop(&UART_DMA_HANDLE);
		UART_DMA_StartReceive();
	}
}

/**
 * @brief  队列字符串（非阻塞）
 */
uint8_t UART_DMA_QueueString(char *str)
{
	return UART_DMA_QueueData((uint8_t *)str, strlen(str));
}

/**
 * @brief  队列数据（非阻塞）
 */
uint8_t UART_DMA_QueueData(uint8_t *data, uint16_t length)
{
	uint32_t primask;

	/* UartCMDTask/GyroTask 都会调用，且 TxCplt 中断会改 head/count，
	 * 队列索引必须临界区保护。 */
	primask = __get_PRIMASK();
	__disable_irq();

	/* 检查队列是否满 */
	if (tx_queue_count >= UART_TX_QUEUE_SIZE)
	{
		__set_PRIMASK(primask);
		return 0; /* 队列满 */
	}

	/* 检查数据长度 */
	if (length > UART_TX_MAX_PACKET_SIZE)
	{
		length = UART_TX_MAX_PACKET_SIZE;
	}

	/* 添加到队列 */
	memcpy(tx_queue[tx_queue_tail].data, data, length);
	tx_queue[tx_queue_tail].length = length;
	tx_queue[tx_queue_tail].in_use = 1;

	/* 更新队列尾指针 */
	tx_queue_tail = (tx_queue_tail + 1) % UART_TX_QUEUE_SIZE;
	tx_queue_count++;

	__set_PRIMASK(primask);

	/* 尝试立即发送 */
	UART_DMA_ProcessTxQueue();

	return 1;
}

/**
 * @brief  处理发送队列
 */
void UART_DMA_ProcessTxQueue(void)
{
	UART_TxPacketTypeDef *packet;
	uint32_t primask;

	primask = __get_PRIMASK();
	__disable_irq();

	/* 如果当前正在发送或队列为空，则返回 */
	if (huart_dma.tx_busy || tx_queue_count == 0)
	{
		__set_PRIMASK(primask);
		return;
	}

	/* 从队列头部获取数据包 */
	packet = &tx_queue[tx_queue_head];

	/* 复制数据到发送缓冲区 */
	memcpy(huart_dma.tx_buffer, packet->data, packet->length);

	/* 设置忙标志 */
	huart_dma.tx_busy = 1;

	__set_PRIMASK(primask);

	/* 启动DMA传输 */
	if (HAL_UART_Transmit_DMA(&UART_DMA_HANDLE, huart_dma.tx_buffer, packet->length) == HAL_OK)
	{
		primask = __get_PRIMASK();
		__disable_irq();

		/* 标记数据包为已发送 */
		packet->in_use = 0;

		/* 更新队列头指针 */
		tx_queue_head = (tx_queue_head + 1) % UART_TX_QUEUE_SIZE;
		tx_queue_count--;

		__set_PRIMASK(primask);
	}
	else
	{
		/* 发送失败，清除忙标志 */
		huart_dma.tx_busy = 0;
	}
}

/**
 * @brief  获取队列状态
 */
uint8_t UART_DMA_GetQueueStatus(void)
{
	return tx_queue_count;
}

/**
 * @brief  修改发送完成回调
 */
void UART_DMA_TxCpltCallback(UART_HandleTypeDef *huart)
{
	if (huart->Instance == UART_DMA_HANDLE.Instance)
	{
		/* 清除忙标志 */
		huart_dma.tx_busy = 0;

		/* 处理队列中的下一个数据包 */
		UART_DMA_ProcessTxQueue();
	}
}

/**
 * @brief  Lightweight float-to-string conversion
 * @note   Uses only stack memory — NO malloc, NO printf_float required.
 *         Works with newlib-nano out of the box.
 * @param  value: float value to convert
 * @param  buf: caller-provided output buffer
 * @param  bufsize: buffer size (>= decimals + 4 recommended)
 * @param  decimals: number of decimal places (0 = integer only)
 * @return pointer to buf
 */
char *ftoa(float value, char *buf, int bufsize, int decimals)
{
	if (bufsize < 4)
	{
		return buf;
	}

	int idx = 0;

	/* Handle negative numbers */
	if (value < 0.0f && idx < bufsize - 1)
	{
		buf[idx++] = '-';
		value = -value;
	}

	/* Pre-round the whole value before splitting (avoids carry propagation) */
	float rounding = 0.5f;
	for (int i = 0; i < decimals; i++)
	{
		rounding *= 0.1f;
	}
	value += rounding;

	/* Clamp to avoid overflow */
	if (value > 2147483647.0f)
	{
		value = 2147483647.0f;
	}

	/* Integer part */
	int int_part = (int)value;
	float frac = value - (float)int_part;

	/* Convert integer to digits (reverse order in temp buffer) */
	char tmp[12];
	int tmp_idx = 0;

	if (int_part == 0)
	{
		tmp[tmp_idx++] = '0';
	}
	else
	{
		while (int_part > 0 && tmp_idx < (int)sizeof(tmp))
		{
			tmp[tmp_idx++] = '0' + (int_part % 10);
			int_part /= 10;
		}
	}

	/* Write integer digits in correct order */
	while (tmp_idx > 0 && idx < bufsize - 1)
	{
		buf[idx++] = tmp[--tmp_idx];
	}

	/* Fractional part */
	if (decimals > 0 && idx < bufsize - 1)
	{
		buf[idx++] = '.';

		for (int i = 0; i < decimals && idx < bufsize - 1; i++)
		{
			frac *= 10.0f;
			int digit = (int)frac;
			buf[idx++] = '0' + (digit % 10);
			frac -= (float)digit;
		}
	}

	buf[idx] = '\0';
	return buf;
}