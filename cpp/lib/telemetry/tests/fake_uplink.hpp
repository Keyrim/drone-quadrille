#pragma once

#include "telemetry.pb.h"
#include "telemetry/constants/telemetry_constants.hpp"
#include "telemetry/services/abs_telemetry_uplink.hpp"
#include "telemetry/services/samples_packer.hpp"
#include "telemetry/services/samples_reader.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <span>
#include <vector>

namespace quadrille::telemetry
{

/** @brief A block of samples sent, for the tests */
struct SentBlock
{
    std::uint32_t start{};           ///< The start it says
    std::uint32_t config{};          ///< The configuration it says
    std::uint32_t lost{};            ///< The samples lost it says
    std::vector<std::uint8_t> bytes; ///< The whole block
};

/**
 * @brief An uplink that keeps every block and every description, and answers what the test sets
 */
class FakeUplink final : public AbsTelemetryUplink
{
  public:
    [[nodiscard]] std::span<std::uint8_t> openBlock() override
    {
        return isFull ? std::span<std::uint8_t>{} : std::span<std::uint8_t>{m_block};
    }

    void sealBlock(std::size_t size) override
    {
        const std::span<const std::uint8_t> bytes = std::span{m_block}.first(size);
        const SamplesPacker::Header header = SamplesReader{bytes, {}}.header();
        samples.push_back({.start = header.start,
                           .config = header.config,
                           .lost = header.lost,
                           .bytes = {bytes.begin(), bytes.end()}});
    }

    [[nodiscard]] bool isBehind() const override
    {
        return behind;
    }

    [[nodiscard]] SendResult sendDescription(const telemetry_Description &record) override
    {
        descriptions.push_back(record);
        return TakeResult(descriptionResults);
    }

    /** @brief Count what was sent @return The blocks and the descriptions */
    [[nodiscard]] std::size_t calls() const
    {
        return samples.size() + descriptions.size();
    }

    std::vector<SentBlock> samples;                  ///< The blocks of samples sent
    std::vector<telemetry_Description> descriptions; ///< The descriptions offered
    bool isFull{false};                              ///< openBlock() gives no place
    bool behind{false};                              ///< The answer of isBehind()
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

  private:
    std::array<std::uint8_t, SAMPLE_BLOCK_SIZE> m_block{}; ///< The block open
};

} // namespace quadrille::telemetry
