#include "datalink/utilities/ring_read.hpp"

#include <cstddef>
#include <cstdint>
#include <span>

namespace quadrille::datalink::ring
{

Pieces received(std::span<const std::uint8_t> ring, std::size_t from, std::size_t to)
{
    if (to >= from)
    {
        return {.first = ring.subspan(from, to - from), .second = {}};
    }
    return {.first = ring.subspan(from), .second = ring.first(to)};
}

} // namespace quadrille::datalink::ring
