#pragma once

#include "telemetry.pb.h"
#include "telemetry/services/abs_telemetry_uplink.hpp"

#include <cstddef>
#include <deque>
#include <vector>

namespace quadrille::telemetry
{

/**
 * @brief An uplink for the tests: keeps each record offered, taken or not, and answers what the
 *        test sets
 */
class FakeUplink final : public AbsTelemetryUplink
{
  public:
    [[nodiscard]] SendResult sendSamples(const telemetry_Samples &record) override
    {
        samples.push_back(record);
        return TakeResult(samplesResults);
    }

    [[nodiscard]] SendResult sendDescription(const telemetry_Description &record) override
    {
        descriptions.push_back(record);
        return TakeResult(descriptionResults);
    }

    /** @brief Count the calls @return The calls of sendSamples() and of sendDescription() */
    [[nodiscard]] std::size_t calls() const
    {
        return samples.size() + descriptions.size();
    }

    std::vector<telemetry_Samples> samples;          ///< The records of samples offered
    std::vector<telemetry_Description> descriptions; ///< The descriptions offered
    std::deque<SendResult> samplesResults;           ///< The next answers of sendSamples(), then OK
    std::deque<SendResult> descriptionResults; ///< The next answers of sendDescription(), then OK

  private:
    static SendResult TakeResult(std::deque<SendResult> &results)
    {
        if (results.empty())
        {
            return SendResult::OK;
        }
        const SendResult result = results.front();
        results.pop_front();
        return result;
    }
};

} // namespace quadrille::telemetry
