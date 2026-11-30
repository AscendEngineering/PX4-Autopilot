/****************************************************************************
 * boards/raspberrypi/rpi-uavfc-r4/nuttx-config/scripts/script.ld
 *
 * PX4 application image for the RP2350, after the 128 KB bootloader.
 * Numbers repeat src/hw_config.h. Hot code runs from SRAM: see .ramfunc.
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

MEMORY
{
	flash (rx)  : ORIGIN = 0x10020000, LENGTH = 3904K  /* after the 128 KB bootloader, before the 64 KB params */
	sram  (rwx) : ORIGIN = 0x20000000, LENGTH = 512K   /* SRAM0-7, striped */
}

OUTPUT_ARCH(arm)
EXTERN(_vectors)
ENTRY(_stext)
EXTERN(board_get_manifest)
SECTIONS
{
	.vectors : {
		_stext = ABSOLUTE(.);
		KEEP(*(.vectors))

		/* Minimum "flash image boot" block, RP2350 datasheet 5.9.5. The ROM
		 * scans the first 4 KB for it; with no VECTOR_TABLE or ENTRY_POINT
		 * item it takes the vector table at the start of the image. */
		_image_def_start = ABSOLUTE(.);
		LONG(0xffffded3)	/* PICOBIN_BLOCK_MARKER_START */
		LONG(0x10210142)	/* IMAGE_TYPE: EXE, Arm, Secure, RP2350 */
		LONG(0x000001ff)	/* LAST item, size 1 */
		LONG(0x00000000)	/* link to self */
		LONG(0xab123579)	/* PICOBIN_BLOCK_MARKER_END */
		_image_def_end = ABSOLUTE(.);
	} > flash

	/* Code that runs from SRAM. Before .text on purpose: ld gives an input
	 * section to the first rule that matches it, so these rules must come
	 * before the .text catch-all. The load image sits in flash between the
	 * vectors and .text; rp23xx_boardearlyinitialize() in src/init.c copies
	 * it before anything placed here can run. Everything that executes
	 * before that copy (__start, rp23xx_clockconfig, the board early init
	 * and its copy loop) must stay in flash; tools/check_ramfunc.py proves
	 * it after every link. */
	/* Constructors and destructors that the .ramfunc rules below would take
	 * with their libraries. They operate one time at start, so they stay in
	 * flash. This section is first for the same reason: the first rule that
	 * matches an input section gets it. */
	.text_cold : {
		INCLUDE flash_cold.ld
	} > flash

	.ramfunc : {
		. = ALIGN(4);
		_sramfunc = ABSOLUTE(.);
		/* 1. anything that asks explicitly: the ROM flash wrapper, the IMU driver */
		*(.ramfunc .ramfunc.*)

		/* Rules 2 to 5 were chosen from the PC profile
		 * by samples per kilobyte, within the 208 KB budget asserted below
		 * and leaving room for the generated EKF list. Everything that runs
		 * before the copy (__start, clocks, the board early init) matches
		 * none of them; tools/check_ramfunc.py proves it after every link. */

		/* 2. NuttX kernel: the scheduler, and from libarch only the interrupt
		 *    and context-switch path plus the SPI, I2C and DMA drivers.
		 *    up_cpu_index stays in flash: __start calls it before the copy. */
		*libsched.a:(.text .text.*)
		*libarch.a:arm_exception.o(.text .text.*)
		*libarch.a:arm_doirq.o(.text .text.*)
		*libarch.a:arm_svcall.o(.text .text.*)
		*libarch.a:arm_saveusercontext.o(.text .text.*)
		*libarch.a:arm_schedulesigaction.o(.text .text.*)
		*libarch.a:arm_sigdeliver.o(.text .text.*)
		*libarch.a:rp23xx_irq.o(.text .text.*)
		*libarch.a:rp23xx_timerisr.o(.text .text.*)
		*libarch.a:rp23xx_spi.o(.text .text.*)
		*libarch.a:rp23xx_i2c.o(.text .text.*)
		*libarch.a:rp23xx_dmac.o(.text .text.*)
		*libarch.a:rp23xx_testset.o(.text .text.*)

		/* 3. PX4 platform: hrt, uORB, work queue, device and cdev layers, perf */
		*libarch_hrt.a:(.text .text.*)
		*libuORB.a:(.text .text.*)
		*libpx4_layer.a:(.text .text.*)
		*libpx4_work_queue.a:(.text .text.*)
		*libdrivers__device.a:(.text .text.*)
		*libcdev.a:(.text .text.*)
		*libperf.a:(.text .text.*)
		*libarch_spi.a:(.text .text.*)

		/* 4. libc and compiler support the profile named. memset, memcpy and
		 *    the 64-bit divide stay in flash: __start and the clock setup call
		 *    them before the copy (the post-link check proves it). */
		*libc.a:arch_strcmp.o(.text .text.*)
		*libc.a:arch_strlen.o(.text .text.*)
		*libc.a:lib_memcmp.o(.text .text.*)
		*libc.a:arch_atomic.o(.text .text.*)
		*libc.a:sem_wait.o(.text .text.*)
		*libc.a:sem_post.o(.text .text.*)
		/* 4a. NuttX serial read layer functions */
		*libdrivers.a:serial.o(.text .text.*)
		*libdrivers.a:serial_io.o(.text .text.*)
		*libfs.a:fs_read.o(.text .text.*)
		*libfs.a:fs_poll.o(.text .text.*)
		*libfs.a:fs_files.o(.text .text.*)
		*libuorb_msgs.a:uORBTopics.cpp.obj(.text .text.*)
		*libgcc.a:_arm_addsubdf3.o(.text .text.*)
		*libgcc.a:_arm_muldivdf3.o(.text .text.*)
		*libgcc.a:_arm_cmpdf2.o(.text .text.*)
		*libgcc.a:_arm_fixdfsi.o(.text .text.*)
		*libgcc.a:_arm_truncdfsf2.o(.text .text.*)
		*libm.a:libm_a-e_sqrt.o(.text .text.*)
		*libm.a:libm_a-s_sin.o(.text .text.*)
		*libm.a:libm_a-s_cos.o(.text .text.*)
		*libm.a:libm_a-k_sin.o(.text .text.*)
		*libm.a:libm_a-k_cos.o(.text .text.*)
		*libm.a:libm_a-e_rem_pio2.o(.text .text.*)
		*libm.a:libm_a-k_rem_pio2.o(.text .text.*)
		*libm.a:libm_a-e_acos.o(.text .text.*)
		*libm.a:libm_a-e_atan2.o(.text .text.*)

		/* 5. Sensor and control path */
		*libdrivers__imu__invensense__icm56686.a:(.text .text.*)
		*libdrivers_accelerometer.a:(.text .text.*)
		*libdrivers_gyroscope.a:(.text .text.*)
		*libvehicle_imu.a:(.text .text.*)
		*libvehicle_angular_velocity.a:(.text .text.*)
		*libvehicle_acceleration.a:(.text .text.*)
		*libdata_validator.a:(.text .text.*)
		*libmodules__mc_rate_control.a:(.text .text.*)
		*libRateControl.a:(.text .text.*)
		*libmodules__control_allocator.a:(.text .text.*)
		*libControlAllocation.a:(.text .text.*)

		/* 5b. Output path: the mixer and the DShot and PWM outputs. They
		 *     operate in each cycle of the control loop. */
		*libmixer_module.a:(.text .text.*)
		*libdrivers__dshot.a:(.text .text.*)
		*libdrivers__pwm_out.a:(.text .text.*)
		*libarch_dshot.a:(.text .text.*)
		*libarch_pio_uart.a:(.text .text.*)
		*libarch_io_pins.a:(.text .text.*)
		*libarch.a:rp23xx_pio.o(.text .text.*)

		/* 6. EKF functions picked from the PC profile by samples per byte
		 *    (48 KB budget); ld finds the file through -L<nuttx-config>/scripts. */
		INCLUDE ramfunc_ekf.ld

		. = ALIGN(4);
		_eramfunc = ABSOLUTE(.);
	} > sram AT > flash
	_lramfunc = LOADADDR(.ramfunc);

	.text : {
		*(.text .text.*)
		*(.fixup)
		*(.gnu.warning)
		*(.rodata .rodata.*)
		*(.gnu.linkonce.t.*)
		*(.glue_7)
		*(.glue_7t)
		*(.got)
		*(.gcc_except_table)
		*(.gnu.linkonce.r.*)
		_etext = ABSOLUTE(.);
	} > flash

	.init_section : {
		_sinit = ABSOLUTE(.);
		KEEP(*(.init_array .init_array.*))
		_einit = ABSOLUTE(.);
	} > flash

	.ARM.extab : {
		*(.ARM.extab*)
	} > flash

	__exidx_start = ABSOLUTE(.);
	.ARM.exidx : {
		*(.ARM.exidx*)
	} > flash
	__exidx_end = ABSOLUTE(.);

	/* rp23xx_start.c copies _eronly to _sdata.._edata before the board init. */
	.data : {
		_sdata = ABSOLUTE(.);
		*(.data .data.*)
		*(.gnu.linkonce.d.*)
		CONSTRUCTORS
		. = ALIGN(4);
		_edata = ABSOLUTE(.);
	} > sram AT > flash

	/* Where rp23xx_start.c copies .data from. Taken from the section's load
	 * address rather than from '.' before it: ld aligns the LMA to the
	 * section's alignment, and an 8-byte aligned initialised object would
	 * otherwise leave _eronly 4 bytes short of the real image. */
	_eronly = LOADADDR(.data);

	.bss : {
		_sbss = ABSOLUTE(.);
		/* The PIO UART DMA rings are aligned to 8 KB, which also aligns this
		 * section. Put them first: the alignment padding then occurs one time. */
		*(.bss.g_pio_uart_rings)
		/* NuttX's RAM vector table (CONFIG_ARCH_RAMVECTORS); VTOR needs the
		 * alignment of the next power of two above the table size. */
		. = ALIGN(512);
		*(.ram_vectors)
		*(.bss .bss.*)
		*(.gnu.linkonce.b.*)
		*(COMMON)
		. = ALIGN(8); /* NuttX's initial MSP is _ebss + idle stack size */
		_ebss = ABSOLUTE(.);
	} > sram

	.stab 0 : { *(.stab) }
	.stabstr 0 : { *(.stabstr) }
	.stab.excl 0 : { *(.stab.excl) }
	.stab.exclstr 0 : { *(.stab.exclstr) }
	.stab.index 0 : { *(.stab.index) }
	.stab.indexstr 0 : { *(.stab.indexstr) }
	.comment 0 : { *(.comment) }
	.debug_abbrev 0 : { *(.debug_abbrev) }
	.debug_info 0 : { *(.debug_info) }
	.debug_line 0 : { *(.debug_line) }
	.debug_pubnames 0 : { *(.debug_pubnames) }
	.debug_aranges 0 : { *(.debug_aranges) }
}

ASSERT(_image_def_end - _image_def_start == 20, "IMAGE_DEF block must be five words")
ASSERT(_image_def_end - ORIGIN(flash) <= 4096, "IMAGE_DEF block must end inside the first 4 KB")
ASSERT(_eronly == LOADADDR(.data), "_eronly must be the .data load address")
ASSERT(SIZEOF(.ramfunc) <= 208K, ".ramfunc exceeds the 208 KB SRAM code budget")
ASSERT(_eramfunc <= _sdata, ".ramfunc must precede .data in SRAM")
ASSERT(LOADADDR(.data) + SIZEOF(.data) <= ORIGIN(flash) + LENGTH(flash), "application image overflows its 3904 KB window")
