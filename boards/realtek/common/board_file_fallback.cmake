# Copyright (c) 2026 Realtek Semiconductor Corp.
# SPDX-License-Identifier: Apache-2.0
#
# Let a board variant use the application's boards/<board>.{conf,overlay}
# when it has no boards/<board>_<variant>.* of its own.
#
# Usage, from a board's pre_dt_board.cmake:
#   include(${ZEPHYR_BASE}/boards/realtek/common/board_file_fallback.cmake)
#   ameba_board_file_fallback(VARIANTS mcuboot)
#
# Disable with -DAMEBA_BOARD_FILE_FALLBACK=OFF.

include_guard(GLOBAL)

# zephyr_build_string() takes the short name from the global BOARD_QUALIFIERS.
function(ameba_find_board_files dir qualifiers kind out)
  set(BOARD_QUALIFIERS ${qualifiers})
  set(found)
  zephyr_file(CONF_FILES ${dir}/boards ${kind} found SUFFIX ${FILE_SUFFIX})
  set(${out} ${found} PARENT_SCOPE)
endfunction()

function(ameba_board_file_fallback)
  cmake_parse_arguments(FALLBACK "" "" "VARIANTS" ${ARGN})

  zephyr_get(AMEBA_BOARD_FILE_FALLBACK)
  if(DEFINED AMEBA_BOARD_FILE_FALLBACK AND NOT AMEBA_BOARD_FILE_FALLBACK)
    return()
  endif()

  # BOARD_QUALIFIERS is "<soc>/<variant>".
  string(REPLACE "/" ";" qualifier_list "${BOARD_QUALIFIERS}")
  list(LENGTH qualifier_list qualifier_count)
  if(qualifier_count LESS 2)
    return()
  endif()
  list(GET qualifier_list 0 base_qualifiers)
  list(SUBLIST qualifier_list 1 -1 variant_list)
  string(JOIN "/" variant ${variant_list})
  if(NOT variant IN_LIST FALLBACK_VARIANTS)
    return()
  endif()

  set(app_dir ${APPLICATION_CONFIG_DIR})

  # Skip if CONF_FILE differs from Zephyr's own lookup, i.e. was set by the user.
  ameba_find_board_files(${app_dir} "${BOARD_QUALIFIERS}" KCONF variant_conf)
  set(auto_conf)
  zephyr_file(CONF_FILES ${app_dir} KCONF auto_conf NAMES "prj.conf" SUFFIX ${FILE_SUFFIX})
  zephyr_file(CONF_FILES ${app_dir}/socs KCONF auto_conf QUALIFIERS SUFFIX ${FILE_SUFFIX})
  list(APPEND auto_conf ${variant_conf})

  if(NOT variant_conf AND "${CONF_FILE}" STREQUAL "${auto_conf}")
    ameba_find_board_files(${app_dir} "${base_qualifiers}" KCONF base_conf)
    if(base_conf)
      # CONF_FILE is final here; PREPEND keeps the user's EXTRA_CONF_FILE last.
      list(PREPEND EXTRA_CONF_FILE ${base_conf})
      set(EXTRA_CONF_FILE ${EXTRA_CONF_FILE} PARENT_SCOPE)
      message(STATUS "Board file fallback: ${base_conf}")
    endif()
  endif()

  # Same for DTC_OVERLAY_FILE, which falls back to <board>.overlay or
  # app.overlay when no boards/ overlay exists.
  ameba_find_board_files(${app_dir} "${BOARD_QUALIFIERS}" DTS variant_dts)
  set(auto_dts)
  zephyr_file(CONF_FILES ${app_dir}/socs DTS auto_dts QUALIFIERS SUFFIX ${FILE_SUFFIX})
  list(APPEND auto_dts ${variant_dts})
  set(top_level_dts)
  if(NOT auto_dts)
    zephyr_file(CONF_FILES ${app_dir} DTS top_level_dts)
    if(NOT top_level_dts)
      zephyr_file(CONF_FILES ${app_dir} DTS top_level_dts NAMES "app.overlay"
                  SUFFIX ${FILE_SUFFIX}
      )
    endif()
    set(auto_dts ${top_level_dts})
  endif()

  if(NOT variant_dts AND "${DTC_OVERLAY_FILE}" STREQUAL "${auto_dts}")
    ameba_find_board_files(${app_dir} "${base_qualifiers}" DTS base_dts)
    if(base_dts AND top_level_dts)
      # The base board uses only the boards/ overlay; do not stack both.
      message(WARNING "Board file fallback skipped for ${base_dts}: "
                      "${top_level_dts} is already used. Add a boards/ overlay "
                      "for ${BOARD}/${BOARD_QUALIFIERS}.")
    elseif(base_dts)
      foreach(overlay ${base_dts})
        file(READ ${overlay} content)
        if(content MATCHES "partition@")
          message(WARNING "${overlay} defines flash partitions; check them "
                          "against the ${BOARD}/${BOARD_QUALIFIERS} layout.")
        endif()
      endforeach()

      list(PREPEND EXTRA_DTC_OVERLAY_FILE ${base_dts})
      set(EXTRA_DTC_OVERLAY_FILE ${EXTRA_DTC_OVERLAY_FILE} PARENT_SCOPE)
      message(STATUS "Board file fallback: ${base_dts}")
    endif()
  endif()
endfunction()
