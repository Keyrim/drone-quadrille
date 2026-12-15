#include "chip/stm32f405/apb_clocks.hpp"

#include "chip/utilities/apb_clock.hpp"

#include <stm32f4xx.h>

#include <cstdint>

namespace quadrille::chip
{

namespace
{

    /** @brief Get the prescaler of a bus: its field PPRE1 or PPRE2 of RCC_CFGR */
    std::uint32_t prescalerOf(ApbBus bus)
    {
        // The address of the peripheral, from CMSIS.
        // NOLINTNEXTLINE(*-pro-type-cstyle-cast,*-pro-type-reinterpret-cast,performance-no-int-to-ptr)
        const std::uint32_t cfgr = RCC->CFGR;
        if (bus == ApbBus::APB1)
        {
            return (cfgr & RCC_CFGR_PPRE1) >> RCC_CFGR_PPRE1_Pos;
        }
        return (cfgr & RCC_CFGR_PPRE2) >> RCC_CFGR_PPRE2_Pos;
    }

} // namespace

std::uint32_t apbClockHz(ApbBus bus)
{
    return apb::clockHz(SystemCoreClock, prescalerOf(bus));
}

std::uint32_t apbTimerClockHz(ApbBus bus)
{
    return apb::timerClockHz(SystemCoreClock, prescalerOf(bus));
}

} // namespace quadrille::chip
