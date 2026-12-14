#include "i2c/stm32f405/basepri_bus_guard.hpp"

#include <FreeRTOSConfig.h>
#include <stm32f4xx.h>

#include <cstdint>

namespace quadrille::i2c
{

std::uint32_t BasepriBusGuard::enter()
{
    const std::uint32_t mask = __get_BASEPRI();
    __set_BASEPRI_MAX(configMAX_SYSCALL_INTERRUPT_PRIORITY);
    // Masked from the next instruction, as FreeRTOS does.
    __ISB();
    __DSB();
    return mask;
}

void BasepriBusGuard::exit(std::uint32_t previous)
{
    __set_BASEPRI(previous);
}

} // namespace quadrille::i2c
