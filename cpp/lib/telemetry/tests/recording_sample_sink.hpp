#pragma once

#include "owned_sample.hpp"

#include "telemetry/services/abs_sample_sink.hpp"

#include <act_os/clock.hpp>

#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

namespace quadrille::telemetry
{

/** @brief A sink for the tests: keeps each sample given a place, and the samples counted lost */
class RecordingSampleSink final : public AbsSampleSink
{
  public:
    std::span<std::byte> reserve(act::os::Clock::time_point time,
                                 std::uint8_t group,
                                 std::uint8_t channels) override
    {
        samples.push_back(
            {.time = time, .group = group, .counts = std::vector<std::int16_t>(channels)});
        return std::as_writable_bytes(std::span{samples.back().counts});
    }

    void countLost(std::uint32_t count) override
    {
        lost += count;
    }

    std::vector<OwnedSample> samples; ///< The samples, in the order of their places
    std::uint32_t lost{0};            ///< The samples counted lost
};

} // namespace quadrille::telemetry
