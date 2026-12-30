#pragma once

#include <act_os/clock.hpp>

#include <cstdint>
#include <vector>

namespace quadrille::telemetry
{

/** @brief A sample for the tests, which holds its counts */
struct OwnedSample
{
    act::os::Clock::time_point time;  ///< The time of the sample, logical
    std::uint8_t group{};             ///< The index of its group
    std::vector<std::int16_t> counts; ///< One per channel of its group
};

} // namespace quadrille::telemetry
