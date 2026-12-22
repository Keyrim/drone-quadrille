#pragma once

#include <act_os/clock.hpp>

#include <cstdint>
#include <span>

namespace quadrille::telemetry
{

/** @brief A sample of a group, as the queue of telemetry gives it: a view, valid as long as the
 *         queue it was read from */
struct QueuedSample
{
    act::os::Clock::time_point time;      ///< The time of the sample, logical
    std::uint8_t group{};                 ///< The index of its group
    std::span<const std::int16_t> counts; ///< Its counts, one per channel of its group
};

} // namespace quadrille::telemetry
