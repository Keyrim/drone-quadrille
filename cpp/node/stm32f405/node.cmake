# What every program of the flight controller board needs to boot: the vector table, the reset
# handler and the memory map.

# No C++ exceptions and no RTTI on a board (rules/coding-rules/cpp.md, CPP-5 and CPP-6), for
# every C++ file of the build, third-party ones included.
add_compile_options($<$<COMPILE_LANGUAGE:CXX>:-fno-exceptions> $<$<COMPILE_LANGUAGE:CXX>:-fno-rtti>)

add_library(node-stm32f405 OBJECT ${CMAKE_CURRENT_LIST_DIR}/startup.cpp)
target_link_libraries(node-stm32f405 PRIVATE quadrille-warnings)

set(linker_script ${CMAKE_CURRENT_LIST_DIR}/stm32f405.ld)
target_link_options(node-stm32f405 INTERFACE -T${linker_script})
set_property(TARGET node-stm32f405 APPEND PROPERTY INTERFACE_LINK_DEPENDS ${linker_script})

# Makes a program of the board: <target>.elf, and <target>.bin, the image to flash at the start
# of the flash.
function(quadrille_stm32f405_executable target)
    add_executable(${target} ${ARGN})
    target_link_libraries(${target} PRIVATE node-stm32f405 quadrille-warnings)
    set_target_properties(${target} PROPERTIES SUFFIX .elf)
    target_link_options(${target} PRIVATE -Wl,-Map=$<TARGET_FILE_DIR:${target}>/${target}.map)
    add_custom_command(TARGET ${target} POST_BUILD
        COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:${target}>
                $<TARGET_FILE_DIR:${target}>/${target}.bin
        COMMENT "Image to flash: ${target}.bin")
endfunction()
