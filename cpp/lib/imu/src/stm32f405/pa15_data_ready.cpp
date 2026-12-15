#include "imu/stm32f405/pa15_data_ready.hpp"

#include "imu/services/abs_data_ready_listener.hpp"
#include "imu/services/abs_data_ready_pin.hpp"

#include <FreeRTOS.h> // IWYU pragma: keep, task.h needs it first
#include <FreeRTOSConfig.h>
#include <stm32f4xx.h>
#include <stm32f4xx_ll_bus.h>
#include <stm32f4xx_ll_exti.h>
#include <stm32f4xx_ll_gpio.h>
#include <stm32f4xx_ll_system.h>

#include <cstdint>

namespace quadrille::imu
{

namespace
{

    /** @brief The object the interrupt is given to, while started */
    // NOLINTNEXTLINE(cppcoreguidelines-avoid-non-const-global-variables): reached by the interrupt
    Pa15DataReady *interruptTarget = nullptr;

    /** @brief The line of EXTI, and the pin, of the data ready */
    constexpr std::uint32_t EXTI_LINE = LL_EXTI_LINE_15;

    // The address of the peripheral, from CMSIS.
    // NOLINTBEGIN(*-pro-type-cstyle-cast,*-pro-type-reinterpret-cast,performance-no-int-to-ptr)

    /** @brief GPIOA, the port of the pin */
    GPIO_TypeDef *gpioa()
    {
        return GPIOA;
    }

    // NOLINTEND(*-pro-type-cstyle-cast,*-pro-type-reinterpret-cast,performance-no-int-to-ptr)

} // namespace

AbsDataReadyPin::StartResult Pa15DataReady::start(AbsDataReadyListener &listener)
{
    m_listener = &listener;
    interruptTarget = this;

    // PA15: an input, pulled down; JTDI at reset, the alternate function the reset gave goes.
    LL_AHB1_GRP1_EnableClock(LL_AHB1_GRP1_PERIPH_GPIOA);
    LL_GPIO_SetPinMode(gpioa(), LL_GPIO_PIN_15, LL_GPIO_MODE_INPUT);
    LL_GPIO_SetPinPull(gpioa(), LL_GPIO_PIN_15, LL_GPIO_PULL_DOWN);

    // EXTI15 from port A, on the rising edge: the clock of SYSCFG first, EXTICR4 is in it.
    LL_APB2_GRP1_EnableClock(LL_APB2_GRP1_PERIPH_SYSCFG);
    LL_SYSCFG_SetEXTISource(LL_SYSCFG_EXTI_PORTA, LL_SYSCFG_EXTI_LINE15);
    LL_EXTI_DisableFallingTrig_0_31(EXTI_LINE);
    LL_EXTI_EnableRisingTrig_0_31(EXTI_LINE);
    LL_EXTI_ClearFlag_0_31(EXTI_LINE);
    LL_EXTI_EnableIT_0_31(EXTI_LINE);

    NVIC_SetPriority(EXTI15_10_IRQn, configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY);
    NVIC_ClearPendingIRQ(EXTI15_10_IRQn);
    NVIC_EnableIRQ(EXTI15_10_IRQn);
    return StartResult::OK;
}

void Pa15DataReady::onInterrupt()
{
    // Cleared before the call: an edge during it pends the line again.
    LL_EXTI_ClearFlag_0_31(EXTI_LINE);
    if (m_listener != nullptr)
    {
        m_listener->onDataReady();
    }
}

} // namespace quadrille::imu

// The interrupt, in the vector table of the node. It also serves the lines 10 to 14, which no
// code uses: a pending bit of the line 15 only is looked at.
// NOLINTBEGIN(readability-identifier-naming): the names of CMSIS

/** @brief The interrupt of the lines 10 to 15 of EXTI */
extern "C" void EXTI15_10_IRQHandler()
{
    if (quadrille::imu::interruptTarget != nullptr &&
        LL_EXTI_IsActiveFlag_0_31(LL_EXTI_LINE_15) != 0U)
    {
        quadrille::imu::interruptTarget->onInterrupt();
    }
}

// NOLINTEND(readability-identifier-naming)
