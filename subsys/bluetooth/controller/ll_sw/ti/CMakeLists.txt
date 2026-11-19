# Copyright (c) 2026 Ayush Singh <ayush@beagleboard.org>
# SPDX-License-Identifier: Apache-2.0

zephyr_library()
zephyr_library_link_libraries(subsys__bluetooth)

zephyr_library_sources(
  lll/lll.c
  hal/cc13xx_cc26xx/aes.c
  hal/cc13xx_cc26xx/cntr.c
  hal/cc13xx_cc26xx/ecb.c
  hal/cc13xx_cc26xx/mayfly.c
  hal/cc13xx_cc26xx/radio/radio.c
  hal/cc13xx_cc26xx/ticker.c
)

zephyr_library_sources_ifdef(CONFIG_BT_CTLR_LE_ENC hal/cc13xx_cc26xx/ccm.c)
zephyr_library_sources_ifdef(CONFIG_BT_BROADCASTER lll/lll_adv.c)
zephyr_library_sources_ifdef(CONFIG_BT_OBSERVER lll/lll_scan.c)

if(CONFIG_BT_CONN)
  zephyr_library_sources(
    lll/lll_clock.c
    lll/lll_conn.c
  )
  zephyr_library_sources_ifdef(CONFIG_BT_PERIPHERAL lll/lll_peripheral.c)
  zephyr_library_sources_ifdef(CONFIG_BT_CENTRAL lll/lll_central.c)
endif()

zephyr_library_include_directories(
  .
  ../../../controller
  ../../../controller/ll_sw
  ../../../controller/include
)

zephyr_library_compile_options_ifdef(
  CONFIG_BT_CTLR_OPTIMIZE_FOR_SPEED
  ${COMPILER_OPTIMIZE_FOR_SPEED_FLAG}
)
