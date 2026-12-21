#include "telemetry/utilities/seconds_held.hpp"

#include "telemetry/constants/telemetry_constants.hpp"
#include "telemetry/constants/telemetry_timings.hpp"

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>

namespace quadrille::telemetry
{

namespace
{

    /** @brief The bytes of the time and of the mask of a row, at most */
    constexpr std::size_t ROW_HEADER_SIZE = 3;

    /** @brief The bytes of the counts of a channel */
    constexpr std::size_t COUNT_SIZE = 2;

} // namespace

std::optional<float> estimateSecondsHeld(std::span<const GroupLoad> groups, std::size_t slots)
{
    std::uint32_t fastest = 0;
    std::size_t rowSize = ROW_HEADER_SIZE;
    for (const GroupLoad &group : groups)
    {
        if (group.hz == 0)
        {
            continue;
        }
        fastest = std::max<std::uint32_t>(fastest, group.hz);
        rowSize += COUNT_SIZE * group.channels;
    }
    if (fastest == 0)
    {
        return std::nullopt;
    }
    // A record leaves full, or once its first sample is a flush period old: it holds the rows of
    // the one or of the other, whichever comes first, and at least one row
    const float rowsThatFit = static_cast<float>(ROWS_SIZE) / static_cast<float>(rowSize);
    const float rowsOfFlush =
        static_cast<float>(fastest) * std::chrono::duration<float>(FLUSH_PERIOD).count();
    const float rowsPerRecord = std::max(1.0F, std::min(rowsThatFit, rowsOfFlush));
    return static_cast<float>(slots) * rowsPerRecord / static_cast<float>(fastest);
}

} // namespace quadrille::telemetry
