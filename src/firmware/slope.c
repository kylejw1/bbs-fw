/*
 * bbs-fw
 *
 * Copyright (C) Daniel Nilsson, 2022.
 *
 * Released under the GPL License, Version 3
 */

#include "fwconfig.h"

#if !SLOPE_FILTER_ALPHA_BETA

#include "slope.h"
#include "sensors.h"
#include "system.h"
#include "util.h"

// A grade is fitted from the altitude readings the display sends: every reading
// is stored with the wheel pulse count, how far the wheel is into its current
// revolution, and the time it arrived. Each new reading triggers a least-squares
// fit of altitude against wheel distance over the readings from the last
// SLOPE_WINDOW_MS.
//
// The revolution fraction matters: at walking pace a 3 s window is only about two
// revolutions, and fitting against whole revolutions there reads the grade up to
// 20% low.
//
// Readings arrive at 8 Hz, so the ring below covers 4 s, enough for the window.
// Slower readings are bounded by the window, faster ones by the ring.
#define SLOPE_WINDOW_MS			3000

// The fit is only refreshed when a reading arrives, so without readings it
// would stay around forever. Report a flat grade once it is this old.
#define SLOPE_STALE_MS			10000

// Above this the distance between the first and last fitted reading does not
// fit in 16 bits.
#define SLOPE_MAX_PULSES		29

// The 8051 has no spare internal RAM for the fit locals, so keep them on the
// stack there. Other targets do not need the qualifier.
#if defined(BBSHD) || defined(BBS02)
#define SLOPE_REENTRANT			__reentrant
#else
#define SLOPE_REENTRANT
#endif

#define ALTITUDE_FIFO_LEN		32

typedef struct
{
	uint16_t epoch;			// firmware ms when the reading arrived
	uint16_t ticks;			// wheel pulse counter at that time
	uint16_t pos;			// ticks * 16 + how far into the revolution, 0-15
	int16_t altitude_cm;	// altitude in cm (the wire value is metres x100)
} altitude_sample_t;

static altitude_sample_t altitude_fifo[ALTITUDE_FIFO_LEN];
static uint8_t altitude_fifo_head;
static uint8_t altitude_fifo_count;

static uint16_t wheel_mm_per_pulse;

static bool slope_valid;
static int16_t slope_permille;
static uint16_t slope_newest_ms;

// Fit accumulators are kept out of the stack as well, see SLOPE_REENTRANT.
static uint16_t slope_pulses;
static int16_t slope_x_span;

static int32_t slope_sum_x;
static int32_t slope_sum_y;
static int32_t slope_sum_xy;
static int32_t slope_sum_xx;
static int32_t slope_num;
static int32_t slope_den;
static int32_t slope_x;
static int32_t slope_y;
static int16_t slope_first_altitude;
static uint16_t slope_first_pos;

static void update_slope();

void slope_push_altitude(int16_t altitude_cm)
{
	// the fraction is folded into a sixteenth-of-a-revolution wheel position so
	// the fit only has to subtract it
	altitude_fifo[altitude_fifo_head].ticks = speed_sensor_get_pulse_counter();
	altitude_fifo[altitude_fifo_head].pos = (uint16_t)(altitude_fifo[altitude_fifo_head].ticks * 16u
		+ speed_sensor_get_pulse_frac());
	altitude_fifo[altitude_fifo_head].epoch = (uint16_t)system_ms();
	altitude_fifo[altitude_fifo_head].altitude_cm = altitude_cm;

	++altitude_fifo_head;

	if (altitude_fifo_head == ALTITUDE_FIFO_LEN)
	{
		altitude_fifo_head = 0;
	}

	if (altitude_fifo_count < ALTITUDE_FIFO_LEN)
	{
		++altitude_fifo_count;
	}

	update_slope();
}

// Ring index arithmetic. Callers walk at most altitude_fifo_count entries from
// the newest index, so an index is always in range: there is no lookup that can
// fail and nothing to check for null. Until the ring is full head == count, so
// such a walk ends on index 0 instead of stepping into entries never written.
static uint8_t previous_index(uint8_t idx)
{
	return idx == 0 ? (uint8_t)(ALTITUDE_FIFO_LEN - 1) : (uint8_t)(idx - 1);
}

static uint8_t next_index(uint8_t idx)
{
	return (idx + 1 == ALTITUDE_FIFO_LEN) ? 0 : (uint8_t)(idx + 1);
}

// The newest reading sits one step back from the next write position, which is
// what altitude_fifo_head points at.
static uint8_t newest_index()
{
	return previous_index(altitude_fifo_head);
}

// Least-squares fit of altitude (cm) against wheel distance over `count`
// readings starting at ring index `first`. The x axis is the wheel travel since
// that first reading in sixteenths of a revolution; the fitted cm per x unit is
// scaled by wheel_mm_per_pulse to get the grade.
static int16_t compute_slope_permille(uint8_t first, uint8_t count) SLOPE_REENTRANT
{
	uint8_t idx = first;
	uint8_t i;

	slope_first_pos = altitude_fifo[first].pos;
	slope_first_altitude = altitude_fifo[first].altitude_cm;

	slope_sum_x = 0;
	slope_sum_y = 0;
	slope_sum_xy = 0;
	slope_sum_xx = 0;

	// first reading first, so the x axis grows the same way the samples were
	// taken
	for (i = 0; i < count; ++i)
	{
		// wheel position wraps at 16 bits, subtract before widening
		slope_x = (int32_t)(uint16_t)(altitude_fifo[idx].pos - slope_first_pos);
		slope_y = (int32_t)altitude_fifo[idx].altitude_cm - slope_first_altitude;

		slope_sum_x += slope_x;
		slope_sum_y += slope_y;
		slope_sum_xy += slope_x * slope_y;
		slope_sum_xx += slope_x * slope_x;

		idx = next_index(idx);
	}

	slope_num = (int32_t)count * slope_sum_xy - slope_sum_x * slope_sum_y;
	slope_den = (int32_t)count * slope_sum_xx - slope_sum_x * slope_sum_x;

	if (slope_den <= 0 || wheel_mm_per_pulse == 0)
	{
		return 0;
	}

	// cm per 1/16 revolution -> permille: 16 * 10 mm/cm * 1000 / wheel_mm_per_pulse
	float slope = (float)slope_num / (float)slope_den;
	float grade = slope * 160000.0f / (float)wheel_mm_per_pulse;

	return (int16_t)CLAMP((int32_t)(grade + (grade >= 0.0f ? 0.5f : -0.5f)), -512, 512);
}

// Only called from slope_push_altitude(), right after a reading was stored, so
// the newest entry carries the current time and the window needs no extra time
// argument.
static void update_slope()
{
	uint16_t now_ms;
	uint8_t newest;
	uint8_t first;
	uint8_t in_window = 0;
	uint8_t idx;
	uint8_t i;

	if (altitude_fifo_count < 2)
	{
		slope_valid = false;
		return;
	}

	newest = newest_index();
	now_ms = altitude_fifo[newest].epoch;
	first = newest;
	idx = newest;

	// Walk back from the newest reading while it is inside the window. The
	// first reading older than SLOPE_WINDOW_MS is not part of the fit even
	// when the ring still holds it; `first` ends up as the oldest included
	// reading.
	for (i = 0; i < altitude_fifo_count; ++i)
	{
		if ((uint16_t)(now_ms - altitude_fifo[idx].epoch) >= SLOPE_WINDOW_MS)
		{
			break;
		}

		first = idx;
		++in_window;
		idx = previous_index(idx);
	}

	// a single reading has no slope
	if (in_window < 2)
	{
		slope_valid = false;
		return;
	}

	slope_pulses = (uint16_t)(altitude_fifo[newest].ticks - altitude_fifo[first].ticks);

	if (slope_pulses > SLOPE_MAX_PULSES || wheel_mm_per_pulse == 0)
	{
		slope_valid = false;
		return;
	}

	// sixteenths of a revolution; 8 of them is about half a wheel, the shortest
	// baseline worth fitting over
	slope_x_span = (int16_t)(uint16_t)(altitude_fifo[newest].pos - altitude_fifo[first].pos);

	if (slope_x_span < 8)
	{
		slope_valid = false;
		return;
	}

	slope_permille = compute_slope_permille(first, in_window);
	slope_newest_ms = altitude_fifo[newest].epoch;
	slope_valid = true;
}

void slope_set_wheel(uint16_t circumference_mm, uint8_t signals_per_rpm)
{
	wheel_mm_per_pulse = (uint16_t)(circumference_mm /
		(signals_per_rpm > 0 ? signals_per_rpm : 1));
}

bool slope_get_grade(int16_t* grade_permille)
{
	if (!slope_valid)
	{
		return false;
	}

	// an old fit is reported as flat instead of holding the last grade forever
	if ((uint16_t)(system_ms() - slope_newest_ms) > SLOPE_STALE_MS)
	{
		*grade_permille = 0;
		return true;
	}

	*grade_permille = slope_permille;

	return true;
}

uint16_t slope_get_age_ms()
{
	if (!slope_valid)
	{
		return 0;
	}

	return (uint16_t)(system_ms() - slope_newest_ms);
}

#else

// nothing to build when the alpha-beta implementation is selected
typedef int slope_disabled;

#endif
