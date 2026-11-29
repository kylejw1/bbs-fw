/*
 * bbs-fw
 *
 * Copyright (C) Daniel Nilsson, 2022.
 *
 * Released under the GPL License, Version 3
 */

#ifndef _SLOPE_H_
#define _SLOPE_H_

#include "intellisense.h"

#include <stdint.h>
#include <stdbool.h>

// Store one altitude reading from the display and refit the grade. The reading
// is stamped with the time it arrived and the wheel pulse count of that moment.
void slope_push_altitude(int16_t altitude_cm);

// Wheel circumference in mm and speed sensor signals per wheel revolution.
// Each implementation takes what it needs: the fit works in mm per pulse, the
// filter turns wheel speed into ground speed.
void slope_set_wheel(uint16_t circumference_mm, uint8_t signals_per_rpm);

// Grade in permille (1000 x rise/run), positive when going uphill. Returns
// false until two readings inside the window have been fitted. Once the newest
// reading is more than 10 s old the grade is reported as 0.
bool slope_get_grade(int16_t* grade_permille);

// Time since the newest altitude reading was received, 0 when there is no
// valid grade.
uint16_t slope_get_age_ms();

#endif
