#include "usart_resources.hpp"

#include "uart/stm32f405/usart_id.hpp"

#include <stm32f4xx.h>
#include <stm32f4xx_ll_bus.h>
#include <stm32f4xx_ll_dma.h>
#include <stm32f4xx_ll_gpio.h>

#include <array>
#include <cstddef>
#include <cstdint>

namespace quadrille::uart::usart
{

namespace
{

    /** @brief The value of PPRE1 or PPRE2 from which its bus is divided: 0b100, divided by 2 */
    constexpr std::uint32_t FIRST_DIVIDER = 4U;

    /** @brief The USARTs of the board, in the order of UsartId */
    constexpr std::array<UsartResources, USART_COUNT> RESOURCES{{
        // USART1. Its requests on DMA 2 (RM0090, 10.3.3): USART1_RX on stream 2, USART1_TX on
        // stream 7, both on channel 4.
        {.usart = USART1_BASE,
         .bus = ApbBus::APB2,
         .usartClock = LL_APB2_GRP1_PERIPH_USART1,
         .gpio = GPIOB_BASE,
         .gpioClock = LL_AHB1_GRP1_PERIPH_GPIOB,
         .txPin = LL_GPIO_PIN_6,
         .rxPin = LL_GPIO_PIN_7,
         .alternate = LL_GPIO_AF_7,
         .dma = DMA2_BASE,
         .dmaClock = LL_AHB1_GRP1_PERIPH_DMA2,
         .receiveStream = LL_DMA_STREAM_2,
         .sendStream = LL_DMA_STREAM_7,
         .channel = LL_DMA_CHANNEL_4,
         .usartInterrupt = USART1_IRQn,
         .receiveInterrupt = DMA2_Stream2_IRQn,
         .sendInterrupt = DMA2_Stream7_IRQn},
        // UART4. Its requests on DMA 1 (RM0090, 10.3.3): UART4_RX on stream 2, UART4_TX on
        // stream 4, both on channel 4.
        {.usart = UART4_BASE,
         .bus = ApbBus::APB1,
         .usartClock = LL_APB1_GRP1_PERIPH_UART4,
         .gpio = GPIOA_BASE,
         .gpioClock = LL_AHB1_GRP1_PERIPH_GPIOA,
         .txPin = LL_GPIO_PIN_0,
         .rxPin = LL_GPIO_PIN_1,
         .alternate = LL_GPIO_AF_8,
         .dma = DMA1_BASE,
         .dmaClock = LL_AHB1_GRP1_PERIPH_DMA1,
         .receiveStream = LL_DMA_STREAM_2,
         .sendStream = LL_DMA_STREAM_4,
         .channel = LL_DMA_CHANNEL_4,
         .usartInterrupt = UART4_IRQn,
         .receiveInterrupt = DMA1_Stream2_IRQn,
         .sendInterrupt = DMA1_Stream4_IRQn},
    }};

} // namespace

const UsartResources &resourcesOf(UsartId id)
{
    return RESOURCES[static_cast<std::size_t>(id)];
}

// The registers of the clocks, from CMSIS.
// NOLINTBEGIN(*-pro-type-cstyle-cast,*-pro-type-reinterpret-cast,performance-no-int-to-ptr)

std::uint32_t apbClockHz(ApbBus bus)
{
    const std::uint32_t prescaler = bus == ApbBus::APB1
                                        ? (RCC->CFGR & RCC_CFGR_PPRE1) >> RCC_CFGR_PPRE1_Pos
                                        : (RCC->CFGR & RCC_CFGR_PPRE2) >> RCC_CFGR_PPRE2_Pos;
    if (prescaler < FIRST_DIVIDER)
    {
        return SystemCoreClock;
    }
    // AHB, at SystemCoreClock, divided by 2^(prescaler - 3) (RM0090, 7.3.3).
    return SystemCoreClock >> (prescaler - FIRST_DIVIDER + 1U);
}

// NOLINTEND(*-pro-type-cstyle-cast,*-pro-type-reinterpret-cast,performance-no-int-to-ptr)

} // namespace quadrille::uart::usart
