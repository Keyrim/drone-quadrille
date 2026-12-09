#include "datalink/utilities/usart_divider.hpp"

#include <cstdint>

namespace quadrille::datalink::usart
{

std::uint32_t divider(std::uint32_t clockHz, std::uint32_t baud)
{
    return (clockHz + baud / 2) / baud;
}

std::uint32_t actualBaud(std::uint32_t clockHz, std::uint32_t divider)
{
    return clockHz / divider;
}

} // namespace quadrille::datalink::usart
