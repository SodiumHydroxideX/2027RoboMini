#include "chassis.h"
#include "pid_store.h"
#include "cmd.h"
#include "tim.h"

#define PWM_PERIOD_COUNTS 8400U /* TIM8: 168 MHz / 8400 = 20 kHz */
#ifdef ROBOMINI_AUTO_WHEEL_TEST
#define WHEEL_TEST_START_DELAY_MS 3000U
#else
#define COMMAND_TIMEOUT_MS 350U
#endif

typedef struct
{
	GPIO_TypeDef *dir_port;
	uint16_t dir_pin;
	uint32_t pwm_channel;
	TIM_HandleTypeDef *encoder;
	int forward_sign;
} Wheel;

/* Front = OLED/USB end. Keep DIR polarity with the connector, not the old label. */
static const Wheel wheels[WHEEL_COUNT] = {
	[LEFT_FRONT]  = {GPIOC, GPIO_PIN_1, TIM_CHANNEL_3, &htim4, -1}, /* J3 */
	[LEFT_REAR]   = {GPIOC, GPIO_PIN_0, TIM_CHANNEL_4, &htim1, -1}, /* J4 */
	[RIGHT_FRONT] = {GPIOB, GPIO_PIN_5, TIM_CHANNEL_2, &htim3,  1}, /* J2 */
	[RIGHT_REAR]  = {GPIOB, GPIO_PIN_0, TIM_CHANNEL_1, &htim2,  1}, /* J1 */
};

static TIM_HandleTypeDef pwm;
#ifdef ROBOMINI_AUTO_WHEEL_TEST
static uint32_t test_armed_ms;
static bool test_running;
#else
static uint32_t last_command_ms;
static bool moving;
static uint32_t last_sample_ms;
static Controller control = {.gains = {
	[LEFT_FRONT] = {.sign = -1}, [LEFT_REAR] = {.sign = -1},
	[RIGHT_FRONT] = {.sign = 1}, [RIGHT_REAR] = {.sign = 1}, [YAW] = {.sign = 1}
}};
static const char *const names[] = {"lf", "lr", "rf", "rr", "yaw"};
static const char *fault;
#endif

bool Chassis_IsMoving(void)
{
#ifdef ROBOMINI_AUTO_WHEEL_TEST
	return test_running;
#else
	return moving;
#endif
}

void Chassis_Init(void)
{
	GPIO_InitTypeDef gpio = {.Mode = GPIO_MODE_OUTPUT_PP};
	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0 | GPIO_PIN_5, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(GPIOC, GPIO_PIN_0 | GPIO_PIN_1, GPIO_PIN_RESET);
	gpio.Pin = GPIO_PIN_0 | GPIO_PIN_5;
	HAL_GPIO_Init(GPIOB, &gpio);
	gpio.Pin = GPIO_PIN_0 | GPIO_PIN_1;
	HAL_GPIO_Init(GPIOC, &gpio);

	__HAL_RCC_TIM8_CLK_ENABLE();
	pwm.Instance = TIM8;
	pwm.Init.Period = PWM_PERIOD_COUNTS - 1U;
	if (HAL_TIM_PWM_Init(&pwm) != HAL_OK)
	{
		Error_Handler();
	}
	TIM_OC_InitTypeDef oc = {.OCMode = TIM_OCMODE_PWM1, .OCPolarity = TIM_OCPOLARITY_HIGH};
	for (unsigned i = 0; i < WHEEL_COUNT; ++i)
	{
		const Wheel *wheel = &wheels[i];
		if (HAL_TIM_PWM_ConfigChannel(&pwm, &oc, wheel->pwm_channel) != HAL_OK ||
			HAL_TIM_PWM_Start(&pwm, wheel->pwm_channel) != HAL_OK ||
			HAL_TIM_Encoder_Start(wheel->encoder, TIM_CHANNEL_ALL) != HAL_OK)
		{
			Error_Handler();
		}
	}

	/* Connect PC6..PC9 to TIM8 CH1..CH4 after starting all outputs at 0%. */
	gpio.Pin = GPIO_PIN_6 | GPIO_PIN_7 | GPIO_PIN_8 | GPIO_PIN_9;
	gpio.Mode = GPIO_MODE_AF_PP;
	gpio.Alternate = GPIO_AF3_TIM8;
	HAL_GPIO_Init(GPIOC, &gpio);
#ifdef ROBOMINI_AUTO_WHEEL_TEST
	test_armed_ms = HAL_GetTick();
#else
	(void)PidStore_Load(control.gains);
	Chassis_ReadEncoderCounts(control.previous);
	last_sample_ms = HAL_GetTick();
#endif
}

#ifndef ROBOMINI_AUTO_WHEEL_TEST
static void stop(void)
{
	for (unsigned i = 0; i < WHEEL_COUNT; ++i)
	{
		__HAL_TIM_SET_COMPARE(&pwm, wheels[i].pwm_channel, 0U);
	}
	moving = false;
	Control_Stop(&control);
}
#endif

static void set_wheel(unsigned index, float duty)
{
	const Wheel *wheel = &wheels[index];
#ifdef ROBOMINI_AUTO_WHEEL_TEST
	const int limit = DEFAULT_DUTY_PERCENT;
#else
	const int limit = Control_DutyLimit(&control);
#endif
	if (duty > limit) duty = limit;
	if (duty < -limit) duty = -limit;
#ifndef ROBOMINI_AUTO_WHEEL_TEST
	control.run.duty[index] = duty;
#endif
	float output = duty * wheel->forward_sign;
	if (output != 0)
	{
		GPIO_PinState dir = output > 0 ? GPIO_PIN_SET : GPIO_PIN_RESET;
		if (HAL_GPIO_ReadPin(wheel->dir_port, wheel->dir_pin) != dir)
		{
			__HAL_TIM_SET_COMPARE(&pwm, wheel->pwm_channel, 0U);
			/* Transfer the zero compare before changing direction. */
			(void)HAL_TIM_GenerateEvent(&pwm, TIM_EVENTSOURCE_UPDATE);
			HAL_GPIO_WritePin(wheel->dir_port, wheel->dir_pin, dir);
		}
	}
	__HAL_TIM_SET_COMPARE(&pwm, wheel->pwm_channel,
		(uint32_t)((output < 0 ? -output : output) * (PWM_PERIOD_COUNTS / 100U) + 0.5f));
}

#ifdef ROBOMINI_AUTO_WHEEL_TEST
void Chassis_Poll(GyroSample gyro)
{
	(void)gyro;
	if (test_running || HAL_GetTick() - test_armed_ms < WHEEL_TEST_START_DELAY_MS)
	{
		return;
	}

	for (unsigned i = 0; i < WHEEL_COUNT; ++i)
	{
		set_wheel(i, DEFAULT_DUTY_PERCENT);
	}
	test_running = true;
	UART_DMA_QueueString("TEST: all wheels at 25% PWM\r\n");
}
#else
static void pid_error(const char *reason)
{
	char reply[48];
	snprintf(reply, sizeof(reply), "ERR pid %s\r\n", reason);
	UART_DMA_QueueString(reply);
}

void Chassis_Poll(GyroSample gyro)
{
	uint32_t now = HAL_GetTick();
	gyro.valid = gyro.valid && now - gyro.time < 250U;
	control.gyro = gyro;
	if (moving && now - last_command_ms >= COMMAND_TIMEOUT_MS)
	{
		stop();
		UART_DMA_QueueString("STOP timeout\r\n");
	}
	uint32_t elapsed = now - last_sample_ms;
	if (elapsed < SAMPLE_MS) return;
	last_sample_ms = now;
	uint32_t counts[WHEEL_COUNT];
	Chassis_ReadEncoderCounts(counts);
	const char *error = Control_Step(&control, counts, elapsed);
	if (error)
	{
		stop();
		fault = error;
		pid_error(error);
	}
	else if (control.run.closed)
	{
		for (unsigned i = 0; i < WHEEL_COUNT; ++i)
			set_wheel(i, control.run.duty[i]);
	}
}

static bool parse_number(const char *text, int min, int max, int *number)
{
	char *end;
	long value = strtol(text, &end, 10);
	if (end == text || *end != '\0' || value < min || value > max)
	{
		return false;
	}
	*number = (int)value;
	return true;
}

static bool parse_mix(char *args[], int max, int demand[WHEEL_COUNT], bool *turning)
{
	int f, r, z, limit;
	if (!parse_number(args[0], -100, 100, &f) || !parse_number(args[1], -100, 100, &r) ||
		!parse_number(args[2], -100, 100, &z) || !parse_number(args[3], 1, max, &limit))
		return false;
	*turning = z != 0;
	return Control_Mix(f, r, z, limit, demand);
}

static bool named_motion(const char *name, int limit, int demand[WHEEL_COUNT], bool *turning)
{
	*turning = false;
	if (!strcmp(name, "forward")) return Control_Mix(100, 0, 0, limit, demand);
	if (!strcmp(name, "back")) return Control_Mix(-100, 0, 0, limit, demand);
	*turning = true;
	if (!strcmp(name, "left")) return Control_Mix(0, 0, 100, limit, demand);
	if (!strcmp(name, "right")) return Control_Mix(0, 0, -100, limit, demand);
	return false;
}

static void report_live(void);

static void drive_command(int argc, char *argv[])
{
	if (argc >= 2 && !strcmp(argv[1], "limit"))
	{
		if (argc != 2)
		{
			int requested;
			if (argc != 3 || !parse_number(argv[2], 1, MAX_DUTY_PERCENT, &requested))
			{
				UART_DMA_QueueString("ERR limit range\r\n");
				return;
			}
			if (moving || control.run.closed)
			{
				UART_DMA_QueueString("ERR limit moving\r\n");
				return;
			}
			control.duty_limit = requested;
		}
		char reply[24];
		snprintf(reply, sizeof(reply), "LIMIT %d\r\n", Control_DutyLimit(&control));
		UART_DMA_QueueString(reply);
		return;
	}
	if (argc == 2 && strcmp(argv[1], "stop") == 0)
	{
		stop();
		fault = NULL;
		UART_DMA_QueueString("OK stop\r\n");
		return;
	}

	/* A delayed refresh must never arm an idle or expired motor, even if it
	 * arrives in the same DMA batch as a stop. Never reset PID state here. */
	if ((argc == 2 || (argc == 3 && !strcmp(argv[2], "live"))) && !strcmp(argv[1], "keep"))
	{
		uint32_t now = HAL_GetTick();
		if (!moving || fault || now - last_command_ms >= COMMAND_TIMEOUT_MS)
		{
			stop();
			UART_DMA_QueueString("STOP timeout\r\n");
			return;
		}
		last_command_ms = now;
		UART_DMA_QueueString("OK keep\r\n");
		if (argc == 3) report_live();
		return;
	}
	if (fault || control.run.closed)
	{
		pid_error("stop_first");
		return;
	}
	int duty, demand[WHEEL_COUNT];
	const int limit = Control_DutyLimit(&control);
	bool turning;
	if ((argc == 3 && parse_number(argv[2], 1, limit, &duty) &&
	     named_motion(argv[1], duty, demand, &turning)) ||
	    (argc == 6 && !strcmp(argv[1], "mix") && parse_mix(argv + 2, limit, demand, &turning)))
	{
		for (unsigned i = 0; i < WHEEL_COUNT; ++i) set_wheel(i, (float)demand[i]);
		last_command_ms = HAL_GetTick();
		moving = true;
		UART_DMA_QueueString("OK drive\r\n");
		return;
	}
	UART_DMA_QueueString("Usage: drive forward|back|left|right 1..limit, mix F R CCW duty, limit [1..100] or stop\r\n");
}

static void wheel_command(int argc, char *argv[])
{
	if (fault || control.run.closed)
	{
		pid_error("stop_first");
		return;
	}
	int duty;
	const int limit = Control_DutyLimit(&control);
	if (argc == 3 && parse_number(argv[2], -limit, limit, &duty))
	{
		for (unsigned i = 0; i < WHEEL_COUNT; ++i)
		{
			if (strcmp(argv[1], names[i]) == 0)
			{
				stop();
				set_wheel(i, (float)duty);
				last_command_ms = HAL_GetTick();
				moving = duty != 0;
				UART_DMA_QueueString("OK wheel\r\n");
				return;
			}
		}
	}
	UART_DMA_QueueString("Usage: wheel lf|lr|rf|rr -limit..limit\r\n");
}

static void report_gains(unsigned i)
{
	Gains g = control.gains[i];
	static char reply[64];
	snprintf(reply, sizeof(reply), "PID %s %d %d %d %d\r\n", names[i], g.kp, g.ki, g.kd, g.sign);
	UART_DMA_QueueString(reply);
}

static void report_live(void)
{
	/* The command task is the only writer. Keep each line below the DMA packet limit. */
	static char reply[UART_TX_MAX_PACKET_SIZE];
	GyroSample g = control.gyro;
	snprintf(reply, sizeof(reply), "YAW %d %d %d %d %d %s\r\n", g.valid,
		g.valid ? (int)(g.angle * 100) : 0, g.valid ? (int)(g.rate * 100) : 0,
		(int)(control.run.error * 100), (int)control.run.correction, fault ? fault : "ok");
	UART_DMA_QueueString(reply);
	/* Four triples of bounded target (6 chars), int32 speed (11) and PWM (5). */
	int n = snprintf(reply, sizeof(reply), "WHEELS");
	for (unsigned i = 0; i < WHEEL_COUNT; ++i)
	{
		n += snprintf(reply + n, sizeof(reply) - n, " %d %d %d%s",
			(int)control.run.target[i], (int)control.speed[i], (int)(control.run.duty[i] * 10),
			i == WHEEL_COUNT - 1 ? "\r\n" : "");
	}
	UART_DMA_QueueString(reply);
}

static const char *pid_run(char *mode, char *args[], bool mix)
{
	if (fault || (moving && !control.run.closed)) return "stop_first";
	bool single = strcmp(mode, "speed") && strcmp(mode, "hold");
	int demand[WHEEL_COUNT], speed;
	bool turning;
	if (mix)
	{
		if (single || !parse_mix(args, MAX_SPEED, demand, &turning)) return "motion";
	}
	else
	{
		if (!parse_number(args[1], 1, MAX_SPEED, &speed)) return "speed";
		if (!named_motion(args[0], speed, demand, &turning)) return "motion";
		if (single)
		{
			if (turning) return "motion";
			bool selected = false;
			for (unsigned i = 0; i < WHEEL_COUNT; ++i)
			{
				if (!strcmp(mode, names[i])) selected = true;
				else demand[i] = 0;
			}
			if (!selected) return "mode";
		}
	}
	const char *error = Control_Start(&control, demand, !turning && !strcmp(mode, "hold"));
	if (error) return error;
	last_command_ms = HAL_GetTick();
	moving = true;
	UART_DMA_QueueString("OK drive\r\n");
	return NULL;
}

static void report_storage(void)
{
	char reply[32];
	snprintf(reply, sizeof(reply), "STORE %s\r\n", PidStore_Status(control.gains));
	UART_DMA_QueueString(reply);
}

static void pid_command(int argc, char *argv[])
{
	if (argc == 2 && !strcmp(argv[1], "live"))
	{
		report_live();
	}
	else if (argc == 2 && !strcmp(argv[1], "get"))
	{
		for (unsigned i = 0; i < LOOP_COUNT; ++i) report_gains(i);
		report_storage();
	}
	else if (argc == 2 && !strcmp(argv[1], "save"))
	{
		if (moving) pid_error("stop_first");
		else if (!PidStore_Save(control.gains)) pid_error("flash");
		else UART_DMA_QueueString("OK pid saved\r\n");
	}
	else if ((argc == 5 && !strcmp(argv[1], "run")) || (argc == 7 && !strcmp(argv[1], "mix")))
	{
		const char *error = pid_run(argv[2], argv + 3, argc == 7);
		if (error) pid_error(error);
	}
	else if (argc == 7 && !strcmp(argv[1], "set"))
	{
		if (moving)
		{
			pid_error("stop_first");
			return;
		}
		Gains g;
		if (!parse_number(argv[3], 0, 1000 * GAIN_SCALE, &g.kp) ||
			!parse_number(argv[4], 0, 1000 * GAIN_SCALE, &g.ki) ||
			!parse_number(argv[5], 0, 1000 * GAIN_SCALE, &g.kd) ||
			!parse_number(argv[6], -1, 1, &g.sign) || !g.sign)
		{
			pid_error("gain");
			return;
		}
		for (unsigned i = 0; i < LOOP_COUNT; ++i)
		{
			if (strcmp(names[i], argv[2])) continue;
			control.gains[i] = g;
			report_gains(i);
			report_storage();
			return;
		}
		pid_error("channel");
	}
	else pid_error("syntax");
}
#endif

void Chassis_ReadEncoderCounts(uint32_t counts[4])
{
	for (unsigned i = 0; i < WHEEL_COUNT; ++i)
	{
		counts[i] = __HAL_TIM_GET_COUNTER(wheels[i].encoder);
	}
}

static void encoder_command(int argc, char *argv[])
{
	(void)argv;
	if (argc != 1)
	{
		UART_DMA_QueueString("Usage: enc\r\n");
		return;
	}
	uint32_t counts[WHEEL_COUNT];
	Chassis_ReadEncoderCounts(counts);
	char reply[96];
	snprintf(reply, sizeof(reply), "ENC lf=%lu lr=%lu rf=%lu rr=%lu\r\n",
		(unsigned long)counts[LEFT_FRONT], (unsigned long)counts[LEFT_REAR],
		(unsigned long)counts[RIGHT_FRONT], (unsigned long)counts[RIGHT_REAR]);
	UART_DMA_QueueString(reply);
}

void Chassis_RegisterCommands(void)
{
#ifdef ROBOMINI_AUTO_WHEEL_TEST
	UART_DMA_QueueString("WHEEL TEST: auto 25% PWM in 3 s. Cut motor power to stop.\r\n");
	UART_DMA_RegisterCommand("enc", encoder_command, "Auto wheel test: read raw encoder counters");
#else
	UART_DMA_RegisterCommand("drive", drive_command, "Drive forward/back/left/right, mix, keep, limit [1..100] or stop [J3 J4 J2 J1]");
	UART_DMA_RegisterCommand("pid", pid_command, "PID tuning: get | set | live | run | mix | save");
	UART_DMA_RegisterCommand("wheel", wheel_command, "Jog one wheel: lf/lr/rf/rr");
	UART_DMA_RegisterCommand("enc", encoder_command, "Read raw encoder counters");
#endif
}
