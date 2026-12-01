add_subdirectory(../rpi_common/adc adc)
add_subdirectory(../rpi_common/hrt hrt)
add_subdirectory(../rpi_common/version version)
add_subdirectory(../rpi_common/board_reset board_reset)
add_subdirectory(../rpi_common/board_critmon board_critmon)
add_subdirectory(../rpi_common/spi spi)
add_subdirectory(../rpi_common/io_pins io_pins)

# PIO DShot backend: only for boards that enable the DShot driver
if(CONFIG_DRIVERS_DSHOT)
	add_subdirectory(../rpi_common/dshot dshot)
endif()

if(CONFIG_DRIVERS_OSD_PIO_OSD)
	add_subdirectory(pio_osd)
endif()

add_subdirectory(../rpi_common/flash flash)
add_subdirectory(pio_uart)
