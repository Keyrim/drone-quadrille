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

# The definitions of the STM32F405 and of its core, and the LL of ST, as headers only
# (docs/decisions/0003-cmsis-and-ll-drivers-on-the-stm32.md). SYSTEM: their warnings are theirs.
set(libs_dir ${CMAKE_CURRENT_LIST_DIR}/../../../libs)
add_library(stm32f405-device INTERFACE)
target_include_directories(stm32f405-device SYSTEM INTERFACE
    ${libs_dir}/CMSIS_6/CMSIS/Core/Include
    ${libs_dir}/cmsis_device_f4/Include
    ${libs_dir}/stm32f4xx-hal-driver/Inc
)
target_compile_definitions(stm32f405-device INTERFACE STM32F405xx)

# FreeRTOS (ADR-0002), its kernel built with its own flags, its configuration from this node.
add_library(freertos_config INTERFACE)
target_include_directories(freertos_config SYSTEM INTERFACE ${CMAKE_CURRENT_LIST_DIR}/freertos)
target_link_libraries(freertos_config INTERFACE stm32f405-device)
set(FREERTOS_PORT GCC_ARM_CM4F CACHE STRING "The port of FreeRTOS")
add_subdirectory(${libs_dir}/FreeRTOS-Kernel ${CMAKE_BINARY_DIR}/libs/FreeRTOS-Kernel SYSTEM)
target_sources(node-stm32f405 PRIVATE ${CMAKE_CURRENT_LIST_DIR}/freertos/hooks.cpp)
target_link_libraries(node-stm32f405 PUBLIC freertos_kernel)

# act_os runs on the FreeRTOS of this node.
set(ACT_OS_PORT act_os_freertos)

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
