/*
 * bbs-fw
 *
 * Copyright (C) Daniel Nilsson, 2022.
 *
 * Released under the GPL License, Version 3
 */

#include "fwconfig.h"

#if SLOPE_FILTER_ALPHA_BETA

#include "slope.h"
#include "sensors.h"
#include "system.h"

// Alpha weights how much of the prediction error goes into the altitude
// estimate, beta how much goes into the climb rate. Both are set in fwconfig.h:
// the barometer is noisy and a grade is a small difference, so beta is kept low
// enough that the climb rate is not dominated by that noise.

// A gap this long makes the old prediction meaningless, so start over instead
// of extrapolating across it.
#define SLOPE_AB_RESET_MS			3000

// Readings closer together than this carry no useful rate information and the
// residual/dt term would explode on them.
#define SLOPE_AB_MIN_DT_MS			20

// Below this ground speed the grade is dominated by sensor noise.
#define SLOPE_AB_MIN_SPEED_MM_S		500

// Climb rate is clamped so one bad residual cannot wind it up for seconds.
#define SLOPE_AB_MAX_RATE_CM_S		300.0f

// Same bound and rounding as the least-squares implementation, +/-51 %.
#define SLOPE_AB_MAX_PERMILLE		512

#define SLOPE_AB_STALE_MS			10000

static float ab_altitude_cm;
static float ab_climb_rate_cm_s;

static int16_t ab_grade_permille;
static uint16_t ab_circumference_mm;
static uint32_t ab_last_ms;
static uint32_t ab_newest_ms;
static uint8_t ab_samples;

static int16_t compute_grade_permille();

void slope_set_wheel(uint16_t circumference_mm, uint8_t signals_per_rpm)
{
	// the filter works in ground speed, so it only needs the circumference
	(void)signals_per_rpm;

	ab_circumference_mm = circumference_mm;
}

void slope_push_altitude(int16_t altitude_cm)
{
	uint32_t now_ms = system_ms();
	uint32_t elapsed_ms = now_ms - ab_last_ms;
	float dt;
	float predicted;
	float residual;

	if (ab_samples == 0 || elapsed_ms > SLOPE_AB_RESET_MS)
	{
		// first reading, or the filter went stale: start from the measurement
		ab_altitude_cm = (float)altitude_cm;
		ab_climb_rate_cm_s = 0.0f;
		ab_samples = 1;
	}
	else
	{
		if (elapsed_ms < SLOPE_AB_MIN_DT_MS)
		{
			return;
		}

		dt = (float)elapsed_ms / 1000.0f;

		// 1. predict where the reading should be
		predicted = ab_altitude_cm + (ab_climb_rate_cm_s * dt);

		// 2. how far the measurement is from the prediction
		residual = (float)altitude_cm - predicted;

		// 3. pull the estimate and the climb rate towards the measurement
		ab_altitude_cm = predicted + (SLOPE_AB_ALPHA * residual);
		ab_climb_rate_cm_s = ab_climb_rate_cm_s + (SLOPE_AB_BETA * (residual / dt));

		if (ab_climb_rate_cm_s > SLOPE_AB_MAX_RATE_CM_S)
		{
			ab_climb_rate_cm_s = SLOPE_AB_MAX_RATE_CM_S;
		}
		else if (ab_climb_rate_cm_s < -SLOPE_AB_MAX_RATE_CM_S)
		{
			ab_climb_rate_cm_s = -SLOPE_AB_MAX_RATE_CM_S;
		}

		if (ab_samples < 2)
		{
			++ab_samples;
		}
	}

	ab_last_ms = now_ms;
	ab_newest_ms = now_ms;
	ab_grade_permille = compute_grade_permille();
}

// Grade from the filtered climb rate and the wheel speed: cm/s over mm/s,
// scaled to permille. The wheel speed is read here, when a reading arrives, so
// the getter stays cheap.
static int16_t compute_grade_permille()
{
	uint32_t speed_mm_s;
	float grade;

	if (ab_circumference_mm == 0)
	{
		return 0;
	}

	// wheel rpm x10 -> mm/s: rpm_x10 * circumference / 600
	speed_mm_s = ((uint32_t)speed_sensor_get_rpm_x10() * ab_circumference_mm) / 600u;

	if (speed_mm_s < SLOPE_AB_MIN_SPEED_MM_S)
	{
		return 0;
	}

	// (cm/s * 10 mm/cm) / (mm/s) * 1000
	grade = (ab_climb_rate_cm_s * 10000.0f) / (float)speed_mm_s;

	if (grade > (float)SLOPE_AB_MAX_PERMILLE)
	{
		grade = (float)SLOPE_AB_MAX_PERMILLE;
	}
	else if (grade < (float)-SLOPE_AB_MAX_PERMILLE)
	{
		grade = (float)-SLOPE_AB_MAX_PERMILLE;
	}

	return (int16_t)(grade + (grade >= 0.0f ? 0.5f : -0.5f));
}

bool slope_get_grade(int16_t* grade_permille)
{
	if (ab_samples < 2)
	{
		return false;
	}

	// an old fit is reported as flat instead of holding the last grade forever
	if ((system_ms() - ab_newest_ms) > SLOPE_AB_STALE_MS)
	{
		*grade_permille = 0;
		return true;
	}

	*grade_permille = ab_grade_permille;

	return true;
}

uint16_t slope_get_age_ms()
{
	if (ab_samples < 2)
	{
		return 0;
	}

	return (uint16_t)(system_ms() - ab_newest_ms);
}

#else

// nothing to build when the least-squares implementation is selected
typedef int slope_alpha_beta_disabled;

#endif
