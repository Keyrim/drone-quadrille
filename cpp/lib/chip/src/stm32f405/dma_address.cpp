#include "chip/stm32f405/dma_address.hpp"

#include <cstdint>

namespace quadrille::chip
{

std::uint32_t dmaAddressOf(const std::uint8_t *bytes)
{
    // An address is 32 bits on the STM32.
    // NOLINTNEXTLINE(*-pro-type-reinterpret-cast): the DMA takes an address as a number
    return static_cast<std::uint32_t>(reinterpret_cast<std::uintptr_t>(bytes));
}

std::uint32_t dmaAddressOf(const std::uint16_t *halfWords)
{
    // An address is 32 bits on the STM32.
    // NOLINTNEXTLINE(*-pro-type-reinterpret-cast): the DMA takes an address as a number
    return static_cast<std::uint32_t>(reinterpret_cast<std::uintptr_t>(halfWords));
}

} // namespace quadrille::chip
