#pragma once

#include "telemetry/constants/telemetry_constants.hpp"
#include "time/types/clocks.hpp"

#include <array>
#include <cstdint>

namespace quadrille::telemetry
{

/** @brief A sample of a group, as the queue of telemetry holds it */
struct QueuedSample
{
    time::TimePoint<time::LogicalClock> time;        ///< The time of the sample
    std::array<std::int16_t, MAX_CHANNELS> counts{}; ///< Its counts, the first `channels`
    std::uint8_t group{};                            ///< The index of its group
    std::uint8_t channels{};                         ///< The channels of its group
};

} // namespace quadrille::telemetry
