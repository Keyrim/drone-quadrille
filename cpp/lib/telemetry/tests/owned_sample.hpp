#pragma once

#include "telemetry/models/queued_sample.hpp"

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

    /**
     * @brief See the sample as the queue gives it
     * @return The view, valid as long as this sample and its counts are not changed
     */
    [[nodiscard]] QueuedSample view() const
    {
        return QueuedSample{.time = time, .group = group, .counts = counts};
    }
};

} // namespace quadrille::telemetry
