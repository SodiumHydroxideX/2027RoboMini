#include "control.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

bool Control_Mix(int forward, int right, int ccw, int limit, int demand[WHEEL_COUNT])
{
	if (forward < -100 || forward > 100 || right < -100 || right > 100 ||
		ccw < -100 || ccw > 100 || limit < 1 || limit > MAX_SPEED) return false;
	/* X layout. Rotation is expressed as tangential wheel speed. */
	int mix[] = {forward + right - ccw, forward - right - ccw,
	             forward - right + ccw, forward + right + ccw};
	int peak = 100;
	for (unsigned i = 0; i < WHEEL_COUNT; ++i)
		if (abs(mix[i]) > peak) peak = abs(mix[i]);
	bool nonzero = false;
	for (unsigned i = 0; i < WHEEL_COUNT; ++i)
	{
		int magnitude = (abs(mix[i]) * limit + peak / 2) / peak;
		demand[i] = mix[i] < 0 ? -magnitude : magnitude;
		if (magnitude) nonzero = true;
	}
	return nonzero;
}

static float clamp(float value, float low, float high)
{
	return value < low ? low : (value > high ? high : value);
}

/* Derivative on measurement. Integrate only when not pushing further into saturation. */
static float step_pid(Gains g, PidState *state, float error, float rate, float dt, float low, float high)
{
	state->derivative += 0.25f * (rate - state->derivative);
	float pd = (g.kp * error - g.kd * state->derivative) / GAIN_SCALE;
	float next = clamp(state->integral + g.ki * error * dt / GAIN_SCALE, low, high);
	float output = pd + next;
	if (!((output > high && error > 0) || (output < low && error < 0)))
	{
		state->integral = next;
	}
	return clamp(output, low, high);
}

void Control_Stop(Controller *c)
{
	memset(&c->run, 0, sizeof(c->run));
}

const char *Control_Start(Controller *c, const int demand[WHEEL_COUNT], bool hold)
{
	if (c->run.closed)
	{
		if (c->run.hold != hold || memcmp(c->run.demand, demand, sizeof(c->run.demand)) != 0)
			return "stop_first";
		return NULL;
	}
	if (hold && !c->gyro.valid) return "gyro";
	if (hold && !c->gains[YAW].kp) return "yaw_gain";
	for (unsigned i = 0; i < WHEEL_COUNT; ++i)
	{
		if ((hold || demand[i]) && !c->gains[i].kp) return "wheel_gain";
	}
	memcpy(c->run.demand, demand, sizeof(c->run.demand));
	c->run.closed = true;
	c->run.hold = hold;
	c->run.heading = c->gyro.angle;
	return NULL;
}

/* J1 (RR) uses 32-bit TIM2, the other counters are 16-bit. */
const char *Control_Step(Controller *c, const uint32_t counts[WHEEL_COUNT], uint32_t elapsed_ms)
{
	float dt = elapsed_ms * 0.001f;
	float acceleration[WHEEL_COUNT];
	for (unsigned i = 0; i < WHEEL_COUNT; ++i)
	{
		uint32_t diff = counts[i] - c->previous[i];
		float delta = (float)(i == RIGHT_REAR ? (int32_t)diff : (int16_t)diff);
		c->previous[i] = counts[i];
		float speed = c->gains[i].sign * delta * 1000.0f / elapsed_ms;
		acceleration[i] = (speed - c->speed[i]) / dt;
		c->speed[i] = speed;
	}
	if (!c->run.closed) return NULL;
	if (elapsed_ms > 3 * SAMPLE_MS) return "timing";
	float scale = 1.0f;
	if (c->run.hold)
	{
		if (!c->gyro.valid) return "gyro";
		Gains yaw = c->gains[YAW];
		float error = fmodf(c->run.heading - c->gyro.angle, 360.0f);
		if (error > 180) error -= 360;
		if (error < -180) error += 360;
		c->run.error = error * yaw.sign;
		int peak = 0;
		for (unsigned i = 0; i < WHEEL_COUNT; ++i)
			if (abs(c->run.demand[i]) > peak) peak = abs(c->run.demand[i]);
		float limit = 0.3f * peak;
		c->run.correction = step_pid(yaw, &c->run.pid[YAW], c->run.error,
			c->gyro.rate * yaw.sign, dt, -limit, limit);
		float maximum = peak + fabsf(c->run.correction);
		if (maximum > MAX_SPEED) scale = MAX_SPEED / maximum;
	}
	for (unsigned i = 0; i < WHEEL_COUNT; ++i)
	{
		int demand = c->run.demand[i];
		float target = scale * (demand + (i < RIGHT_FRONT ? -c->run.correction : c->run.correction));
		/* An idle diagonal pair can briefly participate in yaw correction. */
		if (target * c->run.target[i] <= 0)
		{
			c->run.pid[i] = (PidState){0};
			c->run.stalled_ms[i] = c->run.reversed_ms[i] = 0;
			c->run.duty[i] = 0;
			if (target * c->run.target[i] < 0) target = 0;
		}
		c->run.target[i] = target;
		if (!target) continue;
		float direction = target > 0 ? 1.0f : -1.0f;
		float speed = direction * c->speed[i];
		c->run.stalled_ms[i] = demand && speed <= 0 ? c->run.stalled_ms[i] + elapsed_ms : 0;
		c->run.reversed_ms[i] = speed < 0 ? c->run.reversed_ms[i] + elapsed_ms : 0;
		if (c->run.stalled_ms[i] >= 500) return "encoder";
		if (c->run.reversed_ms[i] >= 160) return "polarity";
		/* A speed overshoot may reduce PWM to zero, never drive in reverse. */
		c->run.duty[i] = direction * step_pid(c->gains[i], &c->run.pid[i],
			direction * target - speed, direction * acceleration[i], dt, 0, (float)Control_DutyLimit(c));
	}
	return NULL;
}
