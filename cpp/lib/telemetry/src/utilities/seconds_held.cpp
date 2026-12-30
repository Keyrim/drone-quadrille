#include "telemetry/utilities/seconds_held.hpp"

#include "telemetry/constants/telemetry_constants.hpp"
#include "telemetry/constants/telemetry_timings.hpp"
#include "utilities/varint.hpp"

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>

namespace quadrille::telemetry
{

std::optional<float> estimateSecondsHeld(std::span<const GroupLoad> groups, std::size_t blocks)
{
    constexpr std::int64_t SECOND_US = 1'000'000;
    std::uint32_t fastest = 0;
    std::size_t bytesPerSecond = 0;
    std::size_t widest = 0; // the bytes of the widest sample
    for (const GroupLoad &group : groups)
    {
        const std::size_t size = 1 + (CHANNEL_COUNT_SIZE * group.channels);
        bytesPerSecond += group.hz * size;
        if (group.hz != 0)
        {
            fastest = std::max<std::uint32_t>(fastest, group.hz);
            widest = std::max(widest, size);
        }
    }
    if (fastest == 0)
    {
        return std::nullopt;
    }
    // The samples of the slower groups have the times of the fastest: one time per row.
    bytesPerSecond += fastest * detail::varintSize(
                                    detail::zigzag(SECOND_US / static_cast<std::int64_t>(fastest)));

    // A block leaves half a sample short of full, on average.
    const std::size_t halfASample = widest / 2;
    const auto room = static_cast<float>(SAMPLE_BLOCK_SIZE - MAX_SAMPLE_BLOCK_HEADER - halfASample);
    const float full = room / static_cast<float>(bytesPerSecond);
    const float flush = std::chrono::duration<float>{FLUSH_PERIOD}.count();
    const std::size_t soon = blocks / 2;
    return (static_cast<float>(soon) * std::min(full, flush)) +
           (static_cast<float>(blocks - soon) * full);
}

} // namespace quadrille::telemetry
