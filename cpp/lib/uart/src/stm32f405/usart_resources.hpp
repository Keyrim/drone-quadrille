#pragma once

#include "uart/stm32f405/usart_id.hpp"

#include <stm32f4xx.h>

#include <cstddef>
#include <cstdint>

namespace quadrille::uart
{

/** @brief The USARTs that UsartId names: the size of a table indexed by it */
inline constexpr std::size_t USART_COUNT = 2;

/** @brief The bus whose clock drives a USART */
enum class ApbBus : std::uint8_t
{
    APB1, ///< APB1, the low-speed bus
    APB2, ///< APB2, the high-speed bus
};

/**
 * @brief What differs between two USARTs of the board: the registers, the clock bus, the pins and
 *        their alternate function, the DMA, its streams and channel, the interrupts
 * @note The peripherals are given by their address, from CMSIS, so that the table is a constant.
 */
struct UsartResources
{
    std::uintptr_t usart{};        ///< The address of the registers of the USART
    ApbBus bus{};                  ///< The bus of its clock
    std::uint32_t usartClock{};    ///< Its clock in the enable register of its bus, LL_APBx_GRP1_*
    std::uintptr_t gpio{};         ///< The address of the port of its pins
    std::uint32_t gpioClock{};     ///< The clock of that port, LL_AHB1_GRP1_PERIPH_GPIOx
    std::uint32_t txPin{};         ///< Its TX pin on that port, LL_GPIO_PIN_x
    std::uint32_t rxPin{};         ///< Its RX pin on that port, LL_GPIO_PIN_x
    std::uint32_t alternate{};     ///< The alternate function of both pins, LL_GPIO_AF_x
    std::uintptr_t dma{};          ///< The address of the DMA of its streams
    std::uint32_t dmaClock{};      ///< The clock of that DMA, LL_AHB1_GRP1_PERIPH_DMAx
    std::uint32_t receiveStream{}; ///< The stream that receives, LL_DMA_STREAM_x
    std::uint32_t sendStream{};    ///< The stream that sends, LL_DMA_STREAM_x
    std::uint32_t channel{};       ///< The channel of both streams, LL_DMA_CHANNEL_x
    IRQn_Type usartInterrupt{};    ///< The interrupt of the USART
    IRQn_Type receiveInterrupt{};  ///< The interrupt of the receive stream
    IRQn_Type sendInterrupt{};     ///< The interrupt of the send stream
};

namespace usart
{

    /**
     * @brief Get what a USART of the board is made of
     * @param id The USART
     * @return Its resources, a constant of the program
     */
    [[nodiscard]] const UsartResources &resourcesOf(UsartId id);

    /**
     * @brief Get the frequency of an APB bus, from the clocks of the chip
     * @note Once the clocks of the chip are set: reads SystemCoreClock and the prescaler of the
     *       bus.
     * @param bus The bus
     * @return Its frequency, in Hz
     */
    [[nodiscard]] std::uint32_t apbClockHz(ApbBus bus);

} // namespace usart

} // namespace quadrille::uart
