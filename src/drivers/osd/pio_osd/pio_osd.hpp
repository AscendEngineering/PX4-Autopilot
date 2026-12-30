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


/** @file pio_osd.hpp Analog OSD on the RP2350 without an OSD chip. This module draws the framebuffer. */

#pragma once

#include <px4_platform_common/atomic.h>
#include <px4_platform_common/module.h>
#include <px4_platform_common/module_params.h>
#include <px4_platform_common/px4_work_queue/ScheduledWorkItem.hpp>
#include <drivers/drv_hrt.h>
#include <uORB/Subscription.hpp>
#include <uORB/SubscriptionInterval.hpp>
#include <uORB/topics/battery_status.h>
#include <uORB/topics/home_position.h>
#include <uORB/topics/input_rc.h>
#include <uORB/topics/parameter_update.h>
#include <uORB/topics/vehicle_global_position.h>
#include <uORB/topics/vehicle_gnss.h>
#include <uORB/topics/vehicle_local_position.h>
#include <uORB/topics/vehicle_status.h>
#include <uORB/topics/vehicle_attitude.h>

#include "char_grid.h"
#include "osd_canvas.h"
#include "osd_fields.h"
#include "standard_detector.h"

class PioOsd : public ModuleBase, public ModuleParams, public px4::ScheduledWorkItem
{
public:
	static Descriptor desc;

	PioOsd();
	~PioOsd() override = default;

	/** @see ModuleBase */
	static int task_spawn(int argc, char *argv[]);

	/** @see ModuleBase */
	static int custom_command(int argc, char *argv[]);

	/** @see ModuleBase */
	static int print_usage(const char *reason = nullptr);

	int print_status() override;

private:
	enum class Content : uint8_t {
		None,
		TestPattern,
		Fields
	};

	void Run() override;

	/** Clear the framebuffer and draw the content for the current line count. */
	void draw(Content content);

	void update_topics();

	/** Draw each element that has its bit set in OSD_PIO_SYMBOLS. */
	void update_fields();

	/* One function for each element. To add an element: a bit in osd_fields.h, a function, a line in ELEMENTS. */
	void draw_battery(const pio_osd::Cell &cell);
	void draw_altitude(const pio_osd::Cell &cell);
	void draw_horizon(const pio_osd::Cell &cell);
	void draw_crosshair(const pio_osd::Cell &cell);
	void draw_flight_mode(const pio_osd::Cell &cell);
	void draw_flight_time(const pio_osd::Cell &cell);
	void draw_home_distance(const pio_osd::Cell &cell);
	void draw_gps_satellites(const pio_osd::Cell &cell);
	void draw_heading(const pio_osd::Cell &cell);
	void draw_rssi(const pio_osd::Cell &cell);

	struct ElementDraw {
		pio_osd::Element element;
		void (PioOsd::*draw)(const pio_osd::Cell &cell);
	};

	static const ElementDraw ELEMENTS[];

	void add_string_centered(const char *str, uint8_t pos_y, int max_length);
	void clear_line(uint8_t pos_x, uint8_t pos_y, int length);
	static const char *get_flight_mode(uint8_t nav_state);

	/* Only Run() draws and changes the standard. A command writes its request here and schedules Run(). */
	px4::atomic<uint8_t> _requested_content{static_cast<uint8_t>(Content::Fields)};

	Content _drawn_content{Content::None};
	bool _first_run{true};

	pio_osd::Canvas _canvas;
	pio_osd::CharGrid _grid;

	pio_osd::StandardDetector _detector;

	uORB::Subscription _battery_sub{ORB_ID(battery_status)};
	uORB::Subscription _local_position_sub{ORB_ID(vehicle_local_position)};
	uORB::Subscription _vehicle_status_sub{ORB_ID(vehicle_status)};
	uORB::Subscription _vehicle_attitude_sub{ORB_ID(vehicle_attitude)};
	uORB::Subscription _home_position_sub{ORB_ID(home_position)};
	uORB::Subscription _global_position_sub{ORB_ID(vehicle_global_position)};
	uORB::Subscription _vehicle_gnss_sub{ORB_ID(vehicle_gnss)};
	uORB::Subscription _input_rc_sub{ORB_ID(input_rc)};
	uORB::SubscriptionInterval _parameter_update_sub{ORB_ID(parameter_update), 1000000};

	/* The elements that are in the framebuffer */
	uint32_t _drawn_symbols{0};

	float _battery_voltage_v{0.f};
	float _battery_discharge_mah{0.f};
	float _battery_remaining{-1.f};
	bool _battery_valid{false};
	float _attitude_q[4] = {1.0, 0.0, 0.0, 0.0};
	const int _q_len{4};
	bool _vehicle_attitude_valid{false};
	float _local_position_z{0.f};
	bool _local_position_valid{false};

	uint8_t _arming_state{0};
	hrt_abstime _arming_timestamp{0};
	uint8_t _nav_state{0};

	double _home_lat{0.};
	double _home_lon{0.};
	bool _home_valid{false};
	double _global_lat{0.};
	double _global_lon{0.};
	bool _global_position_valid{false};
	uint8_t _satellites_used{0};
	bool _gnss_valid{false};
	int32_t _rssi{-1};

	/* Field rate over the last window of the detector, for print_status() */
	hrt_abstime _rate_window_start{0};
	uint32_t _rate_window_fields{0};
	px4::atomic<uint32_t> _field_rate_x10{0};

	DEFINE_PARAMETERS(
		(ParamInt<px4::params::OSD_PIO_SYMBOLS>) _param_osd_pio_symbols
	)
};
