#ifndef ROBOMINI_CONTROL_H
#define ROBOMINI_CONTROL_H

#include <stdbool.h>
#include <stdint.h>

enum { LEFT_FRONT, LEFT_REAR, RIGHT_FRONT, RIGHT_REAR, WHEEL_COUNT, YAW = WHEEL_COUNT, LOOP_COUNT };
enum { SAMPLE_MS = 20, DEFAULT_DUTY_PERCENT = 25, MAX_DUTY_PERCENT = 100,
       MAX_SPEED = 20000, GAIN_SCALE = 10000 };

typedef struct
{
	int kp, ki, kd; /* gain multiplied by GAIN_SCALE, as transmitted */
	int sign;       /* sensor polarity, independent of motor wiring */
} Gains;

typedef struct
{
	float integral, derivative;
} PidState;

typedef struct
{
	uint32_t time;
	float angle, rate;
	bool valid;
} GyroSample;

typedef struct
{
	Gains gains[LOOP_COUNT];
	int duty_limit; /* Runtime only. Never part of the PID Flash record. */
	uint32_t previous[WHEEL_COUNT];
	float speed[WHEEL_COUNT];
	GyroSample gyro;
	/* State cleared on every stop, never on command refresh. */
	struct
	{
		int demand[WHEEL_COUNT];
		float target[WHEEL_COUNT], duty[WHEEL_COUNT];
		uint32_t stalled_ms[WHEEL_COUNT], reversed_ms[WHEEL_COUNT];
		PidState pid[LOOP_COUNT];
		bool closed, hold;
		float heading, error, correction;
	} run;
} Controller;

static inline int Control_DutyLimit(const Controller *c)
{
	return c->duty_limit >= 1 && c->duty_limit <= MAX_DUTY_PERCENT ?
		c->duty_limit : DEFAULT_DUTY_PERCENT;
}

/* Body-frame commands in percent. Output order LF, LR, RF, RR. */
bool Control_Mix(int forward, int right, int ccw, int limit, int demand[WHEEL_COUNT]);
void Control_Stop(Controller *c);
const char *Control_Start(Controller *c, const int demand[WHEEL_COUNT], bool hold);
const char *Control_Step(Controller *c, const uint32_t counts[WHEEL_COUNT], uint32_t elapsed_ms);

#endif
