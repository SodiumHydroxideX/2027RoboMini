/* Standalone bench build. With the OLED at the front, J4 is physically left rear.
 * Only PC9 is connected to TIM8. MX_GPIO_Init leaves PC6..8 low as GPIOs. */
#include "chassis.h"
#include "cmd.h"
#include "tim.h"

enum { PERIOD = 8400, MAX_PWM = 15, TIMEOUT_MS = 350, LIMIT_MS = 2000 };
static TIM_HandleTypeDef pwm;
static GPIO_PinState requested;
static unsigned duty;
static bool locked;
static uint32_t started, refreshed, reported;
static uint16_t initial;

static uint16_t count(void)
{
	return (uint16_t)__HAL_TIM_GET_COUNTER(&htim1);
}

void Chassis_ReadEncoderCounts(uint32_t counts[4])
{
	memset(counts, 0, 4 * sizeof(*counts));
	counts[LEFT_REAR] = count(); /* OLED LR row, physical wheel in this build */
}

bool Chassis_IsMoving(void)
{
	return duty != 0;
}

void Chassis_Init(void)
{
	GPIO_InitTypeDef gpio = {.Pin = GPIO_PIN_0, .Mode = GPIO_MODE_OUTPUT_PP};
	HAL_GPIO_WritePin(GPIOC, GPIO_PIN_0, GPIO_PIN_RESET);
	HAL_GPIO_Init(GPIOC, &gpio);
	__HAL_RCC_TIM8_CLK_ENABLE();
	pwm.Instance = TIM8;
	pwm.Init.Period = PERIOD - 1U;
	TIM_OC_InitTypeDef oc = {.OCMode = TIM_OCMODE_PWM1, .OCPolarity = TIM_OCPOLARITY_HIGH};
	if (HAL_TIM_PWM_Init(&pwm) != HAL_OK ||
		HAL_TIM_PWM_ConfigChannel(&pwm, &oc, TIM_CHANNEL_4) != HAL_OK ||
		HAL_TIM_PWM_Start(&pwm, TIM_CHANNEL_4) != HAL_OK ||
		HAL_TIM_Encoder_Start(&htim1, TIM_CHANNEL_ALL) != HAL_OK)
	{
		Error_Handler();
	}
	gpio.Pin = GPIO_PIN_9;
	gpio.Mode = GPIO_MODE_AF_PP;
	gpio.Alternate = GPIO_AF3_TIM8;
	HAL_GPIO_Init(GPIOC, &gpio);
	initial = count();
}

/* PC0 ODR is the output latch,
 * IDR is the pin sample (STM32F407, RM0090 GPIO registers). */
static unsigned latch(void)
{
	return (GPIOC->ODR & GPIO_PIN_0) != 0U;
}

#ifdef ROBOMINI_J4_LOOP
/* Boot-only bench mode. TIM6 provides the HAL tick before the scheduler starts.
 * LED1/LED2 are active low and show the commanded direction, not wheel motion. */
_Noreturn void Chassis_RunJ4Loop(void)
{
	GPIO_PinState dir = GPIO_PIN_RESET;
	HAL_GPIO_WritePin(LED1_GPIO_Port, LED1_Pin, GPIO_PIN_SET);
	HAL_GPIO_WritePin(LED2_GPIO_Port, LED2_Pin, GPIO_PIN_SET);
	HAL_Delay(3000);
	for (;;)
	{
		HAL_GPIO_WritePin(GPIOC, GPIO_PIN_0, dir);
		HAL_Delay(10);
		if (latch() != (unsigned)dir || HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_0) != dir)
		{
			/* PWM is still zero. Latch the fault until reset. */
			HAL_GPIO_WritePin(LED1_GPIO_Port, LED1_Pin, GPIO_PIN_RESET);
			HAL_GPIO_WritePin(LED2_GPIO_Port, LED2_Pin, GPIO_PIN_RESET);
			Error_Handler();
		}
		HAL_GPIO_WritePin(LED1_GPIO_Port, LED1_Pin, dir);
		HAL_GPIO_WritePin(LED2_GPIO_Port, LED2_Pin, dir == GPIO_PIN_RESET ? GPIO_PIN_SET : GPIO_PIN_RESET);
		__HAL_TIM_SET_COMPARE(&pwm, TIM_CHANNEL_4, MAX_PWM * (PERIOD / 100U));
		HAL_Delay(LIMIT_MS);
		__HAL_TIM_SET_COMPARE(&pwm, TIM_CHANNEL_4, 0U);
		HAL_GPIO_WritePin(LED1_GPIO_Port, LED1_Pin, GPIO_PIN_SET);
		HAL_GPIO_WritePin(LED2_GPIO_Port, LED2_Pin, GPIO_PIN_SET);
		HAL_Delay(1990);
		dir = dir == GPIO_PIN_RESET ? GPIO_PIN_SET : GPIO_PIN_RESET;
	}
}
#endif

static void report(const char *state)
{
	static char line[96];
	uint16_t current = count();
	/* Forward hand rotation decreases TIM1. Account for 16-bit wrap. */
	snprintf(line, sizeof(line), "J4 %s %u %u %u %u %u %d\r\n", state,
		(unsigned)requested, latch(), (unsigned)HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_0),
		(unsigned)(__HAL_TIM_GET_COMPARE(&pwm, TIM_CHANNEL_4) / (PERIOD / 100U)),
		(unsigned)current, (int)(int16_t)(initial - current));
	UART_DMA_QueueString(line);
}

static void halt(const char *reason, bool lock)
{
	__HAL_TIM_SET_COMPARE(&pwm, TIM_CHANNEL_4, 0U);
	/* Commit zero before another command in the same UART packet changes DIR. */
	if (HAL_TIM_GenerateEvent(&pwm, TIM_EVENTSOURCE_UPDATE) != HAL_OK) Error_Handler();
	duty = 0;
	locked = lock;
	report(reason);
}

void Chassis_Poll(GyroSample gyro)
{
	(void)gyro;
	if (!duty) return;
	uint32_t now = HAL_GetTick();
	if (now - refreshed >= TIMEOUT_MS || now - started >= LIMIT_MS)
	{
		halt(now - started >= LIMIT_MS ? "limit" : "timeout", true);
		return;
	}
	/* Leave PWM off until the output and pin both match, including on reversal. */
	if (now - started < 10U) return;
	if (latch() != (unsigned)requested || HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_0) != requested)
	{
		halt("fault", true);
		return;
	}
	__HAL_TIM_SET_COMPARE(&pwm, TIM_CHANNEL_4, duty * (PERIOD / 100U));
	if (reported == started || now - reported >= 200U)
	{
		reported = now;
		report("run");
	}
}

static void command(int argc, char **argv)
{
	if (argc == 2 && !strcmp(argv[1], "stop"))
	{
		halt("stop", false);
		UART_DMA_QueueString("OK stop\r\n");
		return;
	}
	if (locked)
	{
		UART_DMA_QueueString("ERR J4 stop_first\r\n");
		return;
	}
	if (argc != 3 || (strcmp(argv[1], "forward") && strcmp(argv[1], "back")))
	{
		halt("invalid", true);
		return;
	}
	char *end;
	long value = strtol(argv[2], &end, 10);
	if (value < 1 || value > MAX_PWM || *end)
	{
		halt("invalid", true);
		return;
	}
	GPIO_PinState dir = !strcmp(argv[1], "forward") ? GPIO_PIN_RESET : GPIO_PIN_SET;
	if (duty && dir != requested)
	{
		halt("reverse", true);
		return;
	}
	refreshed = HAL_GetTick();
	if (!duty)
	{
		started = reported = refreshed;
		initial = count();
		requested = dir;
		HAL_GPIO_WritePin(GPIOC, GPIO_PIN_0, dir);
	}
	duty = (unsigned)value;
	UART_DMA_QueueString("OK drive\r\n");
}

static void encoder_command(int argc, char **argv)
{
	(void)argc;
	(void)argv;
	report(locked ? "locked" : duty ? "run" : "idle");
}

void Chassis_RegisterCommands(void)
{
	/* Dedicated verb prevents old four-wheel pages from starting this test. */
	UART_DMA_RegisterCommand("j4", command, "J4_ONLY left rear: forward/back 1..15 or stop");
	UART_DMA_RegisterCommand("enc", encoder_command, "Read J4 direction and encoder");
}
