# What every program of the flight controller board needs to boot: the vector table, the reset
# handler and the memory map.

# No C++ exceptions on a board, as on the Wi-Fi module: the unwinder would cost flash.
add_compile_options($<$<COMPILE_LANGUAGE:CXX>:-fno-exceptions>)

add_library(node-stm32f405 OBJECT ${CMAKE_CURRENT_LIST_DIR}/startup.cpp)

set(linker_script ${CMAKE_CURRENT_LIST_DIR}/stm32f405.ld)
target_link_options(node-stm32f405 INTERFACE -T${linker_script})
set_property(TARGET node-stm32f405 APPEND PROPERTY INTERFACE_LINK_DEPENDS ${linker_script})

# Makes a program of the board: <target>.elf, and <target>.bin, the image to flash at the start
# of the flash.
function(quadrille_stm32f405_executable target)
    add_executable(${target} ${ARGN})
    target_link_libraries(${target} PRIVATE node-stm32f405)
    set_target_properties(${target} PROPERTIES SUFFIX .elf)
    target_link_options(${target} PRIVATE -Wl,-Map=$<TARGET_FILE_DIR:${target}>/${target}.map)
    add_custom_command(TARGET ${target} POST_BUILD
        COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:${target}>
                $<TARGET_FILE_DIR:${target}>/${target}.bin
        COMMENT "Image to flash: ${target}.bin")
endfunction()
