# Filter out empty/malformed GEN_ABSOLUTE_SYM_KCONFIG entries in generated configs.c
# caused by unassigned NCS (sdk-nrf) Kconfig symbols under ZMK's Zephyr 4.1 tree.

function(_cornix_sanitize_configs_c)
  set(_cfg "${CMAKE_BINARY_DIR}/zephyr/misc/generated/configs.c")
  if(NOT EXISTS "${_cfg}")
    return()
  endif()

  file(READ "${_cfg}" _raw)
  string(REPLACE ";" "__CORNIX_SEMI__" _escaped "${_raw}")
  string(REPLACE "\n" ";" _lines "${_escaped}")

  set(_out_lines "")
  set(_modified FALSE)

  foreach(_line IN LISTS _lines)
    string(REPLACE "__CORNIX_SEMI__" ";" _orig_line "${_line}")
    if(_orig_line MATCHES "^[ \t]*GEN_ABSOLUTE_SYM(_KCONFIG)?\\([A-Za-z0-9_]+,[ \t]*(0[xX])?[ \t]*\\);[ \t\r]*$")
      message(WARNING "[cornix] Filtering empty configs.c entry: ${_orig_line}")
      set(_modified TRUE)
    else()
      if(_orig_line MATCHES "GEN_ABSOLUTE_SYM"
         AND NOT _orig_line MATCHES "^[ \t]*GEN_ABSOLUTE_SYM(_KCONFIG)?\\([A-Za-z0-9_]+,[ \t]*(-?[0-9]+|0[xX][0-9a-fA-F]+)[ \t]*\\);[ \t\r]*$")
        message(STATUS "[cornix] Unusual configs.c entry: ${_orig_line}")
      endif()
      list(APPEND _out_lines "${_line}")
    endif()
  endforeach()

  if(_modified)
    list(JOIN _out_lines "\n" _joined)
    string(REPLACE "__CORNIX_SEMI__" ";" _final "${_joined}")
    file(WRITE "${_cfg}" "${_final}\n")
  endif()
endfunction()

_cornix_sanitize_configs_c()
cmake_language(DEFER DIRECTORY "${ZEPHYR_BASE}" CALL _cornix_sanitize_configs_c)
cmake_language(DEFER DIRECTORY "${CMAKE_SOURCE_DIR}" CALL _cornix_sanitize_configs_c)
