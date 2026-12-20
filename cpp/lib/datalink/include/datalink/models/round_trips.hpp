#pragma once

#include <act_os/clock.hpp>

#include <cstdint>

namespace quadrille::datalink
{

/** @brief The round trips measured by a link layer: a DATA sent, to its ACK received */
struct RoundTrips
{
    std::uint32_t count{};               ///< How many round trips were measured
    act::os::Clock::duration total{};    ///< Their sum, to give their mean
    act::os::Clock::duration shortest{}; ///< The shortest, 0 while count is 0
    act::os::Clock::duration longest{};  ///< The longest, 0 while count is 0
};

} // namespace quadrille::datalink
