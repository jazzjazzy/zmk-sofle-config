# SPDX-License-Identifier: Apache-2.0

if(CONFIG_SSD1312)
  zephyr_library()
  zephyr_library_sources(drivers/display/ssd1312.c)
endif()
