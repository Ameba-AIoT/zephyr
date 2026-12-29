# Copyright (c) 2026 Realtek Semiconductor Corp.
# SPDX-License-Identifier: Apache-2.0

# The rename runs after every library is archived and before the first link.
# zephyr_pre0 is created later, in ${ZEPHYR_BASE}/CMakeLists.txt, so the hook is
# deferred to the end of the top-level directory.

# Collect every library zephyr_pre0 links, including those reached only through
# another library (e.g. a target that app links), the way CMake expands the
# link line. Static dependencies may be recorded as $<LINK_ONLY:name>; entries
# that are not targets (linker flags) are skipped.
function(ameba_link_closure target out)
  set(seen)
  set(queue ${target})
  while(queue)
    list(POP_FRONT queue cur)
    foreach(prop LINK_LIBRARIES INTERFACE_LINK_LIBRARIES)
      get_property(deps TARGET ${cur} PROPERTY ${prop})
      foreach(dep ${deps})
        string(REGEX REPLACE "^\\$<LINK_ONLY:(.*)>$" "\\1" dep "${dep}")
        if(TARGET ${dep} AND NOT dep IN_LIST seen)
          list(APPEND seen ${dep})
          list(APPEND queue ${dep})
        endif()
      endforeach()
    endforeach()
  endwhile()
  set(${out} ${seen} PARENT_SCOPE)
endfunction()

function(ameba_section_rename_hook)
  # Each data path names the placement files it needs.
  set(groups)
  if(CONFIG_AMEBA_SRAM_OPT_WIFI)
    list(APPEND groups kernel net wifi)
  endif()
  if(CONFIG_AMEBA_SRAM_OPT_ETH)
    list(APPEND groups kernel net eth)
  endif()
  if(NOT groups)
    return()
  endif()
  list(REMOVE_DUPLICATES groups)
  set(configs ${groups})
  list(TRANSFORM configs PREPEND ${CMAKE_CURRENT_FUNCTION_LIST_DIR}/section_placement/)
  list(TRANSFORM configs APPEND .json5)
  list(JOIN groups ", " group_names)

  # Take the archives from what zephyr_pre0 actually links, so every library on
  # the link line is covered without a list kept by hand. Skip INTERFACE
  # libraries (no code) and IMPORTED ones (prebuilt files, not ours to rewrite).
  ameba_link_closure(zephyr_pre0 link_libs)
  set(libs)
  set(archives)
  foreach(lib ${link_libs})
    get_property(lib_type TARGET ${lib} PROPERTY TYPE)
    get_property(lib_imported TARGET ${lib} PROPERTY IMPORTED)
    if(lib_type STREQUAL "STATIC_LIBRARY" AND NOT lib_imported)
      list(APPEND libs ${lib})
      list(APPEND archives $<TARGET_FILE:${lib}>)
    endif()
  endforeach()

  set(stamp ${PROJECT_BINARY_DIR}/ameba_section_rename.stamp)
  add_custom_command(
    OUTPUT ${stamp}
    COMMAND ${PYTHON_EXECUTABLE} ${ZEPHYR_BASE}/soc/realtek/ameba/common/section_rename.py
            --config ${configs}
            --ar ${CMAKE_AR}
            --objcopy ${CMAKE_OBJCOPY}
            --objdump ${CMAKE_OBJDUMP}
            --stamp ${stamp}
            $<$<BOOL:${CONFIG_AMEBA_SECTION_RENAME_STRICT}>:--strict>
            $<$<BOOL:${CMAKE_VERBOSE_MAKEFILE}>:--verbose>
            ${archives}
    DEPENDS ${libs}
            ${configs}
            ${ZEPHYR_BASE}/soc/realtek/ameba/common/section_rename.py
    COMMENT "Renaming sections for SRAM placement: ${group_names}"
    COMMAND_EXPAND_LISTS
    VERBATIM
  )
  add_custom_target(ameba_section_rename DEPENDS ${stamp})
  add_dependencies(zephyr_pre0 ameba_section_rename)
  # ninja does not see the archives change, so relink when the stamp does.
  set_property(TARGET zephyr_interface APPEND PROPERTY INTERFACE_LINK_DEPENDS ${stamp})
endfunction()

cmake_language(DEFER DIRECTORY ${CMAKE_SOURCE_DIR} CALL ameba_section_rename_hook)
