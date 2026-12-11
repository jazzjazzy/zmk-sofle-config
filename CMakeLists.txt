# SPDX-License-Identifier: Apache-2.0

if(CONFIG_SSD1312)
  zephyr_library()
  zephyr_library_sources(drivers/display/ssd1312.c)
endif()

# Our own status screen layout for the 64x128 OLEDs (replaces ZMK's built-in one).
if(CONFIG_SOFLE_STATUS_SCREEN)
  zephyr_library_named(sofle_status_screen)
  zephyr_library_sources(src/status_screen.c)
  zephyr_library_sources_ifdef(CONFIG_SOFLE_BONGO_CAT src/bongo_cat.c src/bongo_cat_art.c)
  zephyr_library_sources_ifdef(CONFIG_SOFLE_LOCK_INDICATORS src/lock_indicators.c src/lock_icons_art.c)
  # ZMK's own headers (zmk/display/widgets/...), from the ZMK app being built.
  zephyr_library_include_directories(${APPLICATION_SOURCE_DIR}/include)
endif()
