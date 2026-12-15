/* Host test. Link with Peripherals/Chassis/control.c and the math library. */
#include "../Peripherals/Chassis/control.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static void test_mix(void)
{
	static const int cases[][7] = {
		/* F, right, CCW, then LF LR RF RR at a limit of 1200. */
		{100,0,0, 1200,1200,1200,1200},
		{0,100,0, 1200,-1200,-1200,1200},
		{0,0,100, -1200,-1200,1200,1200},
		{100,100,0, 1200,0,0,1200},
		{100,-100,0, 0,1200,1200,0},
		{100,100,100, 400,-400,400,1200},
		{25,0,25, 0,0,600,600},
	};
	int d[4];
	for (unsigned i = 0; i < sizeof(cases)/sizeof(cases[0]); ++i)
	{
		const int *v = cases[i];
		for (int s = -1; s <= 1; s += 2)
		{
			assert(Control_Mix(s*v[0], s*v[1], s*v[2], 1200, d));
			for (int j = 0; j < 4; ++j) assert(d[j] == s*v[3+j]);
		}
	}
	assert(!Control_Mix(0,0,0,25,d));
	assert(!Control_Mix(101,0,0,25,d));
	assert(!Control_Mix(0,0,-100,MAX_SPEED+1,d));
	Controller c = {0};
	uint32_t counts[4] = {0};
	for (int i = 0; i < LOOP_COUNT; ++i) c.gains[i] = (Gains){100,0,0,1};
	c.gains[YAW].kp = 10 * GAIN_SCALE;
	c.gyro.valid = true;
	assert(Control_Mix(100,-100,0,1000,d));
	assert(!Control_Start(&c,d,true));
	c.gyro.angle = -5;
	assert(!Control_Step(&c,counts,20));
	assert(c.run.target[0] == -50 && c.run.target[1] == 950);
	assert(c.run.target[2] == 1050 && c.run.target[3] == 50);
	c.gyro.angle = 0;
	assert(!Control_Step(&c,counts,20));
	assert(!c.run.duty[0] && !c.run.duty[3]);
	puts("PASS: X mecanum mixing, normalization, combinations, diagonal yaw and idle wheels");
}

static void test_duty_limits(void)
{
	Controller c = {0};
	uint32_t counts[4] = {0};
	const int demand[4] = {1000, -1000, 1000, -1000};
	for (int i = 0; i < WHEEL_COUNT; ++i)
		c.gains[i] = (Gains){1500, 100, 0, 1};
	assert(Control_DutyLimit(&c) == 25);
	for (int limit = 1; limit <= 100; ++limit)
	{
		c.duty_limit = limit;
		assert(!Control_Start(&c, demand, false));
		assert(!Control_Step(&c, counts, 20));
		for (int i = 0; i < WHEEL_COUNT; ++i)
		{
			assert(c.run.duty[i] == (demand[i] > 0 ? limit : -limit));
			assert(c.run.pid[i].integral == 0);
		}
		Control_Stop(&c);
		assert(Control_DutyLimit(&c) == limit);
	}
	c.duty_limit = 101;
	assert(Control_DutyLimit(&c) == 25);
	puts("PASS: 1..100% limits, both directions, anti-windup and default");
}

int main(void)
{
	test_duty_limits();
	test_mix();
	Controller c = {0};
	uint32_t counts[] = {65535, 65535, 0, 0};
	int forward[] = {1000, 1000, 1000, 1000};
	int back[] = {-1000, -1000, -1000, -1000};
	int single[] = {0, 1000, 0, 0};
	assert(!strcmp(Control_Start(&c, forward, false), "wheel_gain"));
	for (int i = 0; i < WHEEL_COUNT; ++i)
	{
		c.previous[i] = i == RIGHT_REAR ? UINT32_MAX : i == RIGHT_FRONT ? 65535 : 0;
		c.gains[i] = (Gains){100, 100, 0, i < RIGHT_FRONT ? -1 : 1};
	}
	assert(!Control_Step(&c, counts, 20));
	for (int i = 0; i < WHEEL_COUNT; ++i) assert(fabsf(c.speed[i] - 50) < 0.01f);
	counts[RIGHT_REAR] = 65537;
	assert(!Control_Step(&c, counts, 20));
	assert(c.speed[RIGHT_REAR] == 65537 * 50);
	assert(!Control_Step(&c, counts, 20));
	assert(!strcmp(Control_Start(&c, forward, true), "gyro"));
	c.gyro = (GyroSample){0, 179, 0, true};
	assert(!strcmp(Control_Start(&c, forward, true), "yaw_gain"));
	c.gains[YAW] = (Gains){10 * GAIN_SCALE, 0, 0, 1};
	assert(!Control_Start(&c, forward, true));
	c.gyro.angle = -179;
	assert(!Control_Start(&c, forward, true)); /* heartbeat must not recapture heading */
	assert(!Control_Step(&c, counts, 20));
	assert(c.run.error == -2 && c.run.target[LEFT_FRONT] == 1020 && c.run.target[RIGHT_FRONT] == 980);
	assert(c.run.pid[0].integral > 0);
	assert(!strcmp(Control_Start(&c, back, true), "stop_first"));
	c.gyro.valid = false;
	assert(!strcmp(Control_Step(&c, counts, 20), "gyro"));
	Control_Stop(&c);
	assert(!c.run.closed && !c.run.pid[0].integral && !c.run.duty[0]);
	c.gyro.valid = true;
	assert(!Control_Start(&c, back, true));
	c.gyro.angle = -80;
	assert(!Control_Step(&c, counts, 20));
	assert(c.run.correction == -300 && c.run.target[0] == -700 && c.run.target[2] == -1300);
	assert(c.run.duty[0] < 0 && c.run.duty[2] < c.run.duty[0]);
	Control_Stop(&c);
	c.gains[LEFT_REAR].kp = GAIN_SCALE;
	assert(!Control_Start(&c, single, false));
	for (int i = 0; i < 24; ++i) assert(!Control_Step(&c, counts, 20));
	assert(c.run.duty[LEFT_REAR] == 25 && c.run.pid[LEFT_REAR].integral == 0);
	assert(!c.run.duty[0] && !c.run.duty[2] && !c.run.duty[3]);
	assert(!strcmp(Control_Step(&c, counts, 20), "encoder"));
	Control_Stop(&c);
	assert(!Control_Start(&c, single, false));
	for (int i = 0; i < 7; ++i)
	{
		counts[LEFT_REAR]++;
		assert(!Control_Step(&c, counts, 20));
	}
	counts[LEFT_REAR]++;
	assert(!strcmp(Control_Step(&c, counts, 20), "polarity"));
	assert(!strcmp(Control_Step(&c, counts, 61), "timing"));
	puts("PASS: wrap, hold, reverse, limits, reset, single wheel and faults");
	return 0;
}
