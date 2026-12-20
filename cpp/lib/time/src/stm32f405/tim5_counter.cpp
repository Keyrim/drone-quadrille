#include "time/stm32f405/tim5_counter.hpp"

#include "time/stm32f405/abs_compare_listener.hpp"
#include "time/types/clocks.hpp"

#include <FreeRTOSConfig.h>
#include <stm32f4xx.h>
#include <stm32f4xx_ll_bus.h>
#include <stm32f4xx_ll_tim.h>

#include <cstddef>
#include <cstdint>

namespace quadrille::time
{

namespace
{

    /** @brief The frequency of the counter, in Hz: one tick per microsecond */
    constexpr std::uint32_t COUNTER_HZ = 1'000'000U;

    /** @brief The shift of the count of overflows, in the time: above the 32 bits of the counter */
    constexpr unsigned int OVERFLOW_SHIFT = 32U;

    /** @brief Below it, the low 32 bits of the counter have just wrapped */
    constexpr std::uint32_t HALF_RANGE = 0x8000'0000U;

    /** @brief The value of PPRE1 from which APB1 is divided: 0b100, divided by 2 */
    constexpr std::uint32_t PPRE1_FIRST_DIVIDER = 4U;

    /** @brief The counter the interrupt of TIM5 is given to */
    // NOLINTNEXTLINE(cppcoreguidelines-avoid-non-const-global-variables): reached by the interrupt
    Tim5Counter *interruptTarget = nullptr;

    /** @brief TIM5, the timer of the counter */
    TIM_TypeDef *tim5()
    {
        // The address of the peripheral, from CMSIS.
        // NOLINTNEXTLINE(*-pro-type-cstyle-cast,*-pro-type-reinterpret-cast,performance-no-int-to-ptr)
        return TIM5;
    }

    /** @brief Get the frequency of the clock of the timers of APB1, from the clocks of the chip */
    std::uint32_t apb1TimerClockHz()
    {
        // NOLINTNEXTLINE(*-pro-type-cstyle-cast,*-pro-type-reinterpret-cast,performance-no-int-to-ptr)
        const std::uint32_t ppre1 = (RCC->CFGR & RCC_CFGR_PPRE1) >> RCC_CFGR_PPRE1_Pos;
        if (ppre1 < PPRE1_FIRST_DIVIDER)
        {
            return SystemCoreClock;
        }
        // APB1 divided by 2^(ppre1 - 3): its timers run at twice its clock (RM0090, 7.2).
        const std::uint32_t divider = 1U << (ppre1 - PPRE1_FIRST_DIVIDER + 1U);
        return SystemCoreClock / divider * 2U;
    }

    /** @brief Get the index of a channel */
    constexpr std::size_t indexOf(Tim5Counter::Channel channel)
    {
        return static_cast<std::size_t>(channel);
    }

} // namespace

Tim5Counter::Tim5Counter()
{
    interruptTarget = this;
}

void Tim5Counter::start()
{
    if (m_started)
    {
        return;
    }
    m_started = true;

    LL_APB1_GRP1_EnableClock(LL_APB1_GRP1_PERIPH_TIM5);
    LL_TIM_DisableCounter(tim5());
    LL_TIM_SetPrescaler(tim5(), (apb1TimerClockHz() / COUNTER_HZ) - 1U);
    LL_TIM_SetAutoReload(tim5(), UINT32_MAX);
    LL_TIM_SetCounter(tim5(), 0U);
    // Only an overflow raises the update flag: not the update generated next, which loads the
    // prescaler now, and whose flag, raised a few cycles late, would be counted as an overflow.
    LL_TIM_SetUpdateSource(tim5(), LL_TIM_UPDATESOURCE_COUNTER);
    LL_TIM_GenerateEvent_UPDATE(tim5());
    LL_TIM_ClearFlag_UPDATE(tim5());
    LL_TIM_EnableIT_UPDATE(tim5());
    // The matches of every channel are enabled once, here, and never touched again: DIER is
    // shared by the users of the channels, whose tasks would otherwise write it in turn. A channel
    // with no deadline still matches once per turn of the counter, a wake-up its user allows.
    LL_TIM_EnableIT_CC1(tim5());
    LL_TIM_EnableIT_CC2(tim5());
    LL_TIM_EnableIT_CC3(tim5());

    NVIC_SetPriority(TIM5_IRQn, configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY);
    NVIC_EnableIRQ(TIM5_IRQn);
    LL_TIM_EnableCounter(tim5());
}

Duration Tim5Counter::now() const
{
    // Read again when an overflow is counted during the read. An overflow not counted yet, because
    // the interrupt of TIM5 waits behind this code, is seen in its flag.
    for (;;)
    {
        const std::uint32_t high = m_overflows.load();
        const std::uint32_t low = LL_TIM_GetCounter(tim5());
        const bool pendingOverflow = LL_TIM_IsActiveFlag_UPDATE(tim5()) != 0U && low < HALF_RANGE;
        if (m_overflows.load() == high)
        {
            const std::uint64_t overflows = std::uint64_t{high} + (pendingOverflow ? 1U : 0U);
            return Duration{static_cast<Duration::rep>((overflows << OVERFLOW_SHIFT) | low)};
        }
    }
}

void Tim5Counter::attach(Channel channel, AbsCompareListener &listener)
{
    m_listeners[indexOf(channel)] = &listener;
}

// NOLINTNEXTLINE(readability-convert-member-functions-to-static): TIM5 belongs to the object
void Tim5Counter::armCompare(Channel channel, std::uint32_t value)
{
    switch (channel)
    {
        case Channel::CH1:
            LL_TIM_OC_SetCompareCH1(tim5(), value);
            LL_TIM_ClearFlag_CC1(tim5());
            break;
        case Channel::CH2:
            LL_TIM_OC_SetCompareCH2(tim5(), value);
            LL_TIM_ClearFlag_CC2(tim5());
            break;
        case Channel::CH3:
            LL_TIM_OC_SetCompareCH3(tim5(), value);
            LL_TIM_ClearFlag_CC3(tim5());
            break;
    }
}

void Tim5Counter::onInterrupt()
{
    if (LL_TIM_IsActiveFlag_UPDATE(tim5()) != 0U)
    {
        // With no interrupt in between: a more urgent one that reads the time sees the overflow
        // either in its flag or in the count, never in both nor in none.
        const std::uint32_t primask = __get_PRIMASK();
        __disable_irq();
        LL_TIM_ClearFlag_UPDATE(tim5());
        m_overflows.fetch_add(1U);
        __set_PRIMASK(primask);
    }

    if (LL_TIM_IsActiveFlag_CC1(tim5()) != 0U)
    {
        LL_TIM_ClearFlag_CC1(tim5());
        if (AbsCompareListener *listener = m_listeners[indexOf(Channel::CH1)])
        {
            listener->onCompare();
        }
    }
    if (LL_TIM_IsActiveFlag_CC2(tim5()) != 0U)
    {
        LL_TIM_ClearFlag_CC2(tim5());
        if (AbsCompareListener *listener = m_listeners[indexOf(Channel::CH2)])
        {
            listener->onCompare();
        }
    }
    if (LL_TIM_IsActiveFlag_CC3(tim5()) != 0U)
    {
        LL_TIM_ClearFlag_CC3(tim5());
        if (AbsCompareListener *listener = m_listeners[indexOf(Channel::CH3)])
        {
            listener->onCompare();
        }
    }
}

} // namespace quadrille::time

/** @brief The interrupt of TIM5, in the vector table of the node */
// NOLINTNEXTLINE(readability-identifier-naming): the name of CMSIS
extern "C" void TIM5_IRQHandler()
{
    if (quadrille::time::interruptTarget != nullptr)
    {
        quadrille::time::interruptTarget->onInterrupt();
    }
}
