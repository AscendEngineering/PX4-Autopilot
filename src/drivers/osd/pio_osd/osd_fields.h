/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *    used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/


/** @file osd_fields.h The OSD elements: the bit and the position of each one. No PX4 or NuttX dependency. */

#pragma once

#include <stdint.h>

#include "symbols.h"

namespace pio_osd
{

struct FieldRows {
	uint8_t flight_mode;
	uint8_t flight_time;
};

/** Rows of the flight mode and the flight time: 12 and 14 on PAL (as atxxxx), the last two rows on NTSC */
static inline FieldRows field_rows(uint8_t rows)
{
	if (rows >= 15) {
		return {12, 14};
	}

	return {static_cast<uint8_t>(rows - 2), static_cast<uint8_t>(rows - 1)};
}

/** The value is the bit of the element in OSD_PIO_SYMBOLS. Add a new element before Count. */
enum class Element : uint8_t {
	Battery = 0,
	Altitude,
	Horizon,
	Crosshair,
	FlightMode,
	FlightTime,
	HomeDistance,
	GpsSatellites,
	Heading,
	Rssi,
	Count
};

struct Cell {
	uint8_t x;
	uint8_t y;
};

static inline bool element_enabled(uint32_t symbols, Element element)
{
	return (symbols & (1u << static_cast<uint8_t>(element))) != 0;
}

/** Cells of the compass tape. The centre cell shows the heading. */
static constexpr uint8_t COMPASS_WIDTH = 9;

/** Symbol of a compass tape cell. One cell is 22.5 degrees; heading_deg is 0 to 359. */
static inline uint8_t compass_symbol(int heading_deg, uint8_t index)
{
	static constexpr uint8_t POINTS[4] = {
		OSD_SYMBOL_HEADING_N, OSD_SYMBOL_HEADING_E, OSD_SYMBOL_HEADING_S, OSD_SYMBOL_HEADING_W
	};
	const int step = ((heading_deg * 2 + 22) / 45 + index + 16 - COMPASS_WIDTH / 2) % 16;

	if (step % 4 == 0) {
		return POINTS[step / 4];
	}

	return (step % 2 == 0) ? OSD_SYMBOL_HEADING_TICK : OSD_SYMBOL_HEADING_LINE;
}

/** First cell of an element. For the horizon and the crosshair it is the centre cell. */
static inline Cell element_cell(Element element, uint8_t rows)
{
	static constexpr uint8_t LEFT = 1;
	static constexpr uint8_t RIGHT = 22;
	static constexpr uint8_t CENTRE = 15;

	switch (element) {
	case Element::Battery: return {LEFT, 1};

	case Element::Altitude: return {LEFT, 3};

	case Element::Horizon:
	case Element::Crosshair: return {CENTRE, static_cast<uint8_t>((rows - 5) / 2)};

	case Element::FlightMode: return {0, field_rows(rows).flight_mode};

	case Element::FlightTime: return {LEFT, field_rows(rows).flight_time};

	case Element::Rssi: return {RIGHT, 1};

	case Element::GpsSatellites: return {RIGHT, 2};

	case Element::HomeDistance: return {RIGHT, 3};

	case Element::Heading: return {CENTRE - COMPASS_WIDTH / 2, 1};

	case Element::Count:
	default: return {0, 0};
	}
}

} // namespace pio_osd
