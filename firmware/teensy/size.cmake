# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

# Prints how much of the Teensy 4.1's memory a program needs:  cmake -D size=... -D elf=... -D report=... -P size.cmake
# Code runs from RAM1, which the chip shares out in blocks of 32 KB between code and data. The stack gets what is left.
execute_process(COMMAND ${size} -A ${elf} OUTPUT_VARIABLE sections COMMAND_ERROR_IS_FATAL ANY)

function(bytes_of name result)
  string(REGEX MATCH "\n${name} +([0-9]+)" found "${sections}")
  if(found)
    set(${result} ${CMAKE_MATCH_1} PARENT_SCOPE)
  else()
    set(${result} 0 PARENT_SCOPE)
  endif()
endfunction()

bytes_of("\\.text\\.headers" headers)
bytes_of("\\.text\\.code" start_up)
bytes_of("\\.text\\.progmem" constants)
bytes_of("\\.text\\.itcm" code)
bytes_of("\\.ARM\\.exidx" unwind)
bytes_of("\\.data" data)
bytes_of("\\.bss" zeroed)
bytes_of("\\.bss\\.dma" ram2)
bytes_of("\\.text\\.csf" trailer)
bytes_of("\\.got" got)

math(EXPR flash "(${headers} + ${start_up} + ${constants} + ${code} + ${unwind} + ${data} + ${trailer}) / 1024")
math(EXPR blocks "(${code} + ${unwind} + 32767) / 32768")
math(EXPR code_kb "(${code} + ${unwind}) / 1024")
math(EXPR variables "(${data} + ${zeroed}) / 1024")
math(EXPR stack "512 - ${blocks} * 32 - ${variables}")
math(EXPR ram2_kb "${ram2} / 1024")
set(text "Flash  ${flash} KB of 7936 KB
RAM1   code ${code_kb} KB, variables ${variables} KB, left for the stack ${stack} KB of 512 KB
RAM2   ${ram2_kb} KB of 512 KB
")
file(WRITE ${report} "${text}")
message("${text}")
if(stack LESS 64)
  message(FATAL_ERROR "Less than 64 KB of RAM1 is left for the stack.")
endif()
if(got GREATER 0)
  message(FATAL_ERROR "The program has a table of addresses (.got) that the start-up code of the Teensy does not fill, "
                      "so it would crash. Something is compiled as position-independent code.")
endif()
