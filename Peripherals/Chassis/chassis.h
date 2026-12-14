#ifndef CHASSIS_H
#define CHASSIS_H

#include "control.h"

void Chassis_Init(void);
#ifdef ROBOMINI_J4_LOOP
_Noreturn void Chassis_RunJ4Loop(void);
#endif
void Chassis_RegisterCommands(void);
void Chassis_Poll(GyroSample gyro);
bool Chassis_IsMoving(void);
/* Raw timer counts in left-front, left-rear, right-front, right-rear order. */
void Chassis_ReadEncoderCounts(uint32_t counts[4]);

#endif
