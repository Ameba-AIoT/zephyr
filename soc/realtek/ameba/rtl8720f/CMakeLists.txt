# Copyright (c) 2026 Realtek Semiconductor Corp.
# SPDX-License-Identifier: Apache-2.0

zephyr_include_directories(${ZEPHYR_BASE}/drivers)
zephyr_include_directories(.)

zephyr_sources(soc.c)

zephyr_linker_sources(RAMFUNC_SECTION ${CMAKE_CURRENT_LIST_DIR}/../common/ram_function_section.ld)
zephyr_linker_sources(RAM_SECTIONS SORT_KEY 0x0 boot_section.ld)
zephyr_linker_sources(SECTIONS psram_section.ld)
# ld.bfd 2.38 (asdk-12.3.1) counts DWARF debug sections (VMA=0) toward the
# FLASH region and reports a false overflow; discard them, same as amebag2.
zephyr_linker_sources(SECTIONS ${CMAKE_CURRENT_LIST_DIR}/discard_debug.ld)
set(SOC_LINKER_SCRIPT ${CMAKE_CURRENT_LIST_DIR}/../common/linker_cortex_m.ld CACHE INTERNAL "")

set(PYTHON_SCRIPT_ARGS
    --soc ${CONFIG_SOC_SERIES}
    --bin-file ${ZEPHYR_BINARY_DIR}/${KERNEL_BIN_NAME}
    --out-dir ${CMAKE_BINARY_DIR}
    --module-dir ${ZEPHYR_HAL_REALTEK_MODULE_DIR}
)

file(GLOB BIN_FILES "${ZEPHYR_HAL_REALTEK_MODULE_DIR}/zephyr/blobs/ameba/${CONFIG_SOC_SERIES}/bin/*.bin")

if(BIN_FILES)
  include(${CMAKE_CURRENT_LIST_DIR}/../common/floader_sboot.cmake)

  if(CONFIG_TFM_BL2)
    # The TLVs TF-M BL2 reads the RSIP settings from (boot_prepare.c)
    set_property(TARGET zephyr_property_target APPEND PROPERTY TFM_CMAKE_OPTIONS
      -DCONFIG_AMEBA_RSIP_IV_TYPE_IN_TLV=${CONFIG_AMEBA_RSIP_IV_TYPE_IN_TLV}
      -DCONFIG_AMEBA_RSIP_CFG_TYPE_IN_TLV=${CONFIG_AMEBA_RSIP_CFG_TYPE_IN_TLV})

    # Package the KM55NS blob and Zephyr NS image as one signed app.bin
    set(ameba_prj_name RTL8720F)
    file(MAKE_DIRECTORY ${CMAKE_BINARY_DIR}/${ameba_prj_name}_gcc_project)
    configure_file(${ZEPHYR_HAL_REALTEK_MODULE_DIR}/ameba/${CONFIG_SOC_SERIES}/manifest.json5 ${CMAKE_BINARY_DIR}/${ameba_prj_name}_gcc_project/manifest.json5 COPYONLY)
    file(COPY ${ZEPHYR_HAL_REALTEK_MODULE_DIR}/ameba/${CONFIG_SOC_SERIES}/ameba_layout.ld DESTINATION ${CMAKE_BINARY_DIR}/${ameba_prj_name}_gcc_project/)
    execute_process(COMMAND_ERROR_IS_FATAL ANY
      COMMAND ${PYTHON_EXECUTABLE} ${ZEPHYR_HAL_REALTEK_MODULE_DIR}/ameba/scripts/axf2bin.py helper manifest-fmt
              --output-file ${CMAKE_BINARY_DIR}/${ameba_prj_name}_gcc_project/manifest_formatted.json
      WORKING_DIRECTORY ${CMAKE_BINARY_DIR}/${ameba_prj_name}_gcc_project
    )
    set_property(GLOBAL APPEND PROPERTY extra_post_build_commands
      COMMAND ${CMAKE_NM} ${ZEPHYR_BINARY_DIR}/${KERNEL_ELF_NAME} | sort > ${ZEPHYR_BINARY_DIR}/${KERNEL_NAME}.raw.map
      COMMAND ${CMAKE_OBJDUMP} -d ${ZEPHYR_BINARY_DIR}/${KERNEL_ELF_NAME} > ${ZEPHYR_BINARY_DIR}/${KERNEL_NAME}.asm
      COMMAND ${CMAKE_COMMAND} -E make_directory "${CMAKE_BINARY_DIR}/images"
    )
    set_property(GLOBAL APPEND PROPERTY extra_post_build_byproducts ${KERNEL_NAME}.raw.map ${KERNEL_NAME}.asm)

    set_target_properties(zephyr_property_target PROPERTIES SIGNING_SCRIPT
      ${CMAKE_CURRENT_LIST_DIR}/../common/mcuboot_app_image.cmake)
    set_target_properties(zephyr_property_target PROPERTIES ameba_output_prefix app)
    set_target_properties(zephyr_property_target PROPERTIES ameba_soc_name ${ameba_prj_name})
    set_target_properties(zephyr_property_target PROPERTIES origin_secondary_image
      ${ZEPHYR_HAL_REALTEK_MODULE_DIR}/zephyr/blobs/ameba/${CONFIG_SOC_SERIES}/bin/km55ns_image2_all.bin)
  else()
    add_custom_target(raw.map ALL
      DEPENDS ${ZEPHYR_BINARY_DIR}/${KERNEL_NAME}.raw.map
    )
    add_custom_command(
      OUTPUT ${ZEPHYR_BINARY_DIR}/${KERNEL_NAME}.raw.map
      COMMAND ${CMAKE_NM} ${ZEPHYR_BINARY_DIR}/${KERNEL_ELF_NAME} | sort > ${ZEPHYR_BINARY_DIR}/${KERNEL_NAME}.raw.map
      COMMAND ${CMAKE_OBJDUMP} -d ${ZEPHYR_BINARY_DIR}/${KERNEL_ELF_NAME} > ${ZEPHYR_BINARY_DIR}/${KERNEL_NAME}.asm
      COMMAND ${PYTHON_EXECUTABLE} ${ZEPHYR_HAL_REALTEK_MODULE_DIR}/ameba/scripts/merge_bin.py ${PYTHON_SCRIPT_ARGS}
      DEPENDS
        ${ZEPHYR_BINARY_DIR}/${KERNEL_ELF_NAME}
        ${ZEPHYR_HAL_REALTEK_MODULE_DIR}/ameba/${CONFIG_SOC_SERIES}/manifest.json5
        ${ZEPHYR_HAL_REALTEK_MODULE_DIR}/ameba/scripts/merge_bin.py
    )
  endif()
else()
  message(WARNING "Missing Realtek blobs. Run: `west blobs fetch hal_realtek`")
endif()
