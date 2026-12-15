#pragma once

#include "telemetry/models/queued_sample.hpp"
#include "telemetry/services/abs_sample_sink.hpp"

#include <cstdint>
#include <vector>

namespace quadrille::telemetry
{

/** @brief A sink for the tests: keeps each sample pushed, and the samples counted lost */
class RecordingSampleSink final : public AbsSampleSink
{
  public:
    void push(const QueuedSample &sample) override
    {
        samples.push_back(sample);
    }

    void countLost(std::uint32_t count) override
    {
        lost += count;
    }

    std::vector<QueuedSample> samples; ///< The samples pushed, in order
    std::uint32_t lost{0};             ///< The samples counted lost
};

} // namespace quadrille::telemetry
