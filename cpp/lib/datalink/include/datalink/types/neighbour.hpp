#pragma once

#include <cstdint>

namespace quadrille::datalink
{

/** @brief How a link tells its neighbours apart: what it needs to send a frame back to one */
using Neighbour = std::uint64_t;

} // namespace quadrille::datalink
