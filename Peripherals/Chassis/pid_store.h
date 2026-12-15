#ifndef ROBOMINI_PID_STORE_H
#define ROBOMINI_PID_STORE_H

#include "control.h"

bool PidStore_Load(Gains gains[LOOP_COUNT]);
bool PidStore_Save(const Gains gains[LOOP_COUNT]);
const char *PidStore_Status(const Gains gains[LOOP_COUNT]);

#endif
