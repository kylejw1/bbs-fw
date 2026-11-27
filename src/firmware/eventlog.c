/*
 * bbs-fw
 *
 * Copyright (C) Daniel Nilsson, 2022.
 *
 * Released under the GPL License, Version 3
 */

#include "eventlog.h"
#include "uart.h"

static bool is_enabled;

void eventlog_init(bool enabled)
{
	is_enabled = enabled;
}

bool eventlog_is_enabled()
{
	return is_enabled;
}

void eventlog_set_enabled(bool enabled)
{
	is_enabled = enabled;
}

void eventlog_write(uint8_t evt)
{
	if (!is_enabled)
	{
		return;
	}

	uart_write(0xee);
	uart_write(evt);
	uart_write((uint8_t)0xee + evt);
}
// One live snapshot for the middleman dashboard: grade, cadence and the two
// motor targets, all from the same control-loop pass.
//
//   0xEB, flags, target current %, target speed %,
//         cadence rpm x10 (hi/lo), grade permille (hi/lo), checksum
//
// Flags bit 0 says the grade is valid; before the first completed slope fit the
// middleman must show "--" rather than 0 %. Everything is big-endian, matching
// the other frames, and serialised byte by byte rather than by copying a struct
// -- the 8051 compiler is free to pad and order a struct however it likes.
void eventlog_write_snapshot(uint8_t target_current_percent, uint8_t target_speed_percent,
                             uint16_t cadence_rpm_x10, int16_t grade_permille, bool grade_valid)
{
	if (!is_enabled)
	{
		return;
	}

	uint8_t checksum = 0;
	uint8_t flags = grade_valid ? 0x01 : 0x00;

	uart_write(0xeb); checksum += 0xeb;
	uart_write(flags); checksum += flags;
	uart_write(target_current_percent); checksum += target_current_percent;
	uart_write(target_speed_percent); checksum += target_speed_percent;
	uart_write((uint8_t)(cadence_rpm_x10 >> 8)); checksum += (uint8_t)(cadence_rpm_x10 >> 8);
	uart_write((uint8_t)cadence_rpm_x10); checksum += (uint8_t)cadence_rpm_x10;
	uart_write((uint8_t)(grade_permille >> 8)); checksum += (uint8_t)(grade_permille >> 8);
	uart_write((uint8_t)grade_permille); checksum += (uint8_t)grade_permille;
	uart_write(checksum);
}

void eventlog_write_data(uint8_t evt, int16_t data)
{
	if (!is_enabled)
	{
		return;
	}

	uint8_t checksum = 0;

	uart_write(0xed); checksum += (uint8_t)0xed;
	uart_write(evt); checksum += evt;
	uart_write((uint8_t)(data >> 8)); checksum += (uint8_t)(data >> 8);
	uart_write((uint8_t)data); checksum += (uint8_t)data;
	uart_write(checksum);
}
