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

/**
 * @file pio_ws2812.cpp
 *
 * WS2812 (NeoPixel) backend of the neopixel driver for the RP2350.
 *
 * A PIO state machine with the 3-instruction ws2812 program sends the frame.
 * The program and the state machine come from the NuttX allocator, thus a
 * second driver can use the same PIO block (the analog OSD on the
 * rpi-uavfc-r4). A frame is one FIFO word for each LED and at most 8 LEDs:
 * it is in the FIFO before the state machine starts, thus no DMA is
 * necessary and a late writer cannot cut a frame in two.
 */

#include <px4_platform_common/px4_config.h>
#include <px4_platform_common/log.h>
#include <arch/board/board.h>
#include <px4_arch/micro_hal.h>
#include <drivers/drv_hrt.h>
#include <drivers/drv_neopixel.h>
#include <errno.h>
#include <stdint.h>
#include "arm_internal.h"
#include "hardware/rp23xx_pio.h"
#include "rp23xx_gpio.h"
/* The NuttX PIO header compares an enum with a limit in a parameter check: -Wtype-limits stops the build */
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wtype-limits"
#include "rp23xx_pio.h"
#include "rp23xx_pio_instructions.h"
#pragma GCC diagnostic pop

#include "ws2812.pio.h"

#if !defined(GPIO_RGB_LED) || !defined(BOARD_PIO_WS2812_PIO)
#  error "the board must define GPIO_RGB_LED and BOARD_PIO_WS2812_PIO"
#endif

#if BOARD_PIO_WS2812_PIO != 2
#  error "the WS2812 backend supports PIO2 only"
#endif

#define WS_PIO              2u
#define WS_GPIO_FUNC        RP23XX_GPIO_FUNC_PIO2

/* The pin number is that of GPIO0 to GPIO31 (GPIOBASE 0) */
static_assert(GPIO_RGB_LED < 32, "the LED pin must be below GPIO32");

/* 10 PIO clocks for each bit at 800 kHz: a PIO clock of 8 MHz, divider 18.75 */
static_assert(BOARD_SYS_FREQ == 150000000, "the WS2812 divider is for a system clock of 150 MHz");
static_assert(ws2812_3_T1 + ws2812_3_T2 + ws2812_3_T3 == 10, "the WS2812 bit must be 10 PIO clocks");
#define WS_CLKDIV_INT       18u
#define WS_CLKDIV_FRAC      192u

#define WS_BITS_PER_LED     24u
#define WS_MAX_LEDS         8u      /* the depth of the TX FIFO */
#define WS_LED_US           30u     /* 24 bits of 1.25 us */
#define WS_LATCH_US         300u    /* the line must be low for this time before a new frame */
#define WS_MARGIN_US        20u

/* CTRL is for all the state machines of the block: change the enable bit with the atomic aliases only */
#define WS_SM_ENABLE        (1u << _sm)
#define WS_TXSTALL          (1u << (RP23XX_PIO_FDEBUG_TXSTALL_SHIFT + _sm))

static bool _initialised;
static rp23xx_pio_program_t _program;
static uint32_t _program_offset;
static uint32_t _sm;
static int _led_count;
static bool _frame_sent;                /* a frame was started since the initialization */
static hrt_abstime _line_free_time;     /* the end of the last frame plus the latch time */

/* Wait until the last frame is on the wire and the LEDs took it. The state machine is then at "out", line low. */
static int wait_for_line()
{
	/* A signal can end the sleep early: read the time again */
	for (;;) {
		const hrt_abstime now = hrt_absolute_time();

		if (now >= _line_free_time) {
			break;
		}

		px4_usleep(_line_free_time - now);
	}

	/* The frame time is fixed, thus the state machine is at "out" with no data here. If not, the block has a fault. */
	if (_frame_sent && (getreg32(RP23XX_PIO_FDEBUG(WS_PIO)) & WS_TXSTALL) == 0) {
		return -EIO;
	}

	return OK;
}

int neopixel_init(neopixel::NeoLEDData *led_data, int number_of_packages)
{
	if (_initialised) {
		return -EALREADY;
	}

	if (number_of_packages < 1 || number_of_packages > (int)WS_MAX_LEDS) {
		PX4_ERR("%d LEDs: the WS2812 backend has a limit of %u", number_of_packages, WS_MAX_LEDS);
		return -EINVAL;
	}

	_program.instructions = ws2812_3_program_instructions;
	_program.length = sizeof(ws2812_3_program_instructions) / sizeof(ws2812_3_program_instructions[0]);
	_program.origin = -1;

	/* The claims that can fail come first: these functions stop the system when they cannot do the claim */
	if (!rp23xx_pio_can_add_program(WS_PIO, &_program)) {
		PX4_ERR("no PIO%u instruction memory for the WS2812 LED", WS_PIO);
		return -ENOMEM;
	}

	const int sm = rp23xx_pio_claim_unused_sm(WS_PIO, false);

	if (sm < 0) {
		PX4_ERR("no free PIO%u state machine for the WS2812 LED", WS_PIO);
		return -EBUSY;
	}

	_sm = (uint32_t)sm;
	_program_offset = rp23xx_pio_add_program(WS_PIO, &_program);

	/* Shift left with autopull after 24 bits: bits 31 to 8 of a word go out, G then R then B. All the FIFO for TX. */
	rp23xx_pio_sm_config config = rp23xx_pio_get_default_sm_config();
	rp23xx_sm_config_set_wrap(&config, _program_offset + ws2812_3_wrap_target, _program_offset + ws2812_3_wrap);
	rp23xx_sm_config_set_sideset(&config, 2, true, false);
	rp23xx_sm_config_set_sideset_pins(&config, GPIO_RGB_LED);
	rp23xx_sm_config_set_out_pins(&config, GPIO_RGB_LED, 1);
	rp23xx_sm_config_set_set_pins(&config, GPIO_RGB_LED, 1);
	rp23xx_sm_config_set_out_shift(&config, false, true, WS_BITS_PER_LED);
	rp23xx_sm_config_set_fifo_join(&config, RP23XX_PIO_FIFO_JOIN_TX);
	rp23xx_sm_config_set_clkdiv_int_frac(&config, WS_CLKDIV_INT, WS_CLKDIV_FRAC);

	/* The steps of rp23xx_pio_sm_init(), which writes all of CTRL to change the enable bit */
	clrbits_reg32(WS_SM_ENABLE, RP23XX_PIO_CTRL(WS_PIO));
	rp23xx_pio_sm_set_config(WS_PIO, _sm, &config);
	rp23xx_pio_sm_clear_fifos(WS_PIO, _sm);
	putreg32(((1u << RP23XX_PIO_FDEBUG_TXOVER_SHIFT) | (1u << RP23XX_PIO_FDEBUG_RXUNDER_SHIFT)
		  | (1u << RP23XX_PIO_FDEBUG_TXSTALL_SHIFT) | (1u << RP23XX_PIO_FDEBUG_RXSTALL_SHIFT)) << _sm,
		 RP23XX_PIO_FDEBUG(WS_PIO));
	rp23xx_pio_sm_restart(WS_PIO, _sm);
	rp23xx_pio_sm_clkdiv_restart(WS_PIO, _sm);
	rp23xx_pio_sm_exec(WS_PIO, _sm, pio_encode_jmp(_program_offset));

	/* The line low, then the pad to the PIO block */
	rp23xx_pio_sm_exec(WS_PIO, _sm, pio_encode_set(pio_pins, 0));
	rp23xx_pio_sm_exec(WS_PIO, _sm, pio_encode_set(pio_pindirs, 1));
	px4_arch_configgpio(GPIO_RGB_LED | GPIO_FUN(WS_GPIO_FUNC));

	/* The state machine stays disabled until the first write */
	_frame_sent = false;
	_line_free_time = hrt_absolute_time() + WS_LATCH_US;
	_led_count = number_of_packages;
	_initialised = true;
	return OK;
}

int neopixel_write(neopixel::NeoLEDData *led_data, int number_of_packages)
{
	if (!_initialised) {
		return -ENODEV;
	}

	if (led_data == nullptr || number_of_packages < 1 || number_of_packages > _led_count) {
		return -EINVAL;
	}

	const int ret = wait_for_line();

	if (ret != OK) {
		return ret;
	}

	/* A state machine that runs empties the FIFO while the words go in: load the frame with it stopped */
	clrbits_reg32(WS_SM_ENABLE, RP23XX_PIO_CTRL(WS_PIO));

	for (int i = 0; i < number_of_packages; i++) {
		putreg32(led_data[i].data.l << 8, RP23XX_PIO_TXF(WS_PIO, _sm));
	}

	/* Write 1 to clear: the flag then shows the end of this frame */
	putreg32(WS_TXSTALL, RP23XX_PIO_FDEBUG(WS_PIO));
	setbits_reg32(WS_SM_ENABLE, RP23XX_PIO_CTRL(WS_PIO));
	_frame_sent = true;
	/* The time is read after the start, thus the end time is not too early */
	_line_free_time = hrt_absolute_time() + (hrt_abstime)number_of_packages * WS_LED_US + WS_LATCH_US + WS_MARGIN_US;
	return OK;
}

int neopixel_deinit(void)
{
	if (!_initialised) {
		return OK;
	}

	/* Do not cut a frame: the LEDs would show a part of it */
	wait_for_line();
	_initialised = false;
	clrbits_reg32(WS_SM_ENABLE, RP23XX_PIO_CTRL(WS_PIO));

	/* The line stays low without the PIO block */
	px4_arch_configgpio(PX4_MAKE_GPIO_OUTPUT_CLEAR(GPIO_RGB_LED));

	rp23xx_pio_remove_program(WS_PIO, &_program, _program_offset);
	rp23xx_pio_sm_unclaim(WS_PIO, _sm);
	return OK;
}
