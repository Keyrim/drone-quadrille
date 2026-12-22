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

namespace
{

    /** @brief The records over which samples are placed, to find the rows of one */
    constexpr std::size_t ESTIMATED_RECORDS = 12; // a multiple of 2, 3 and 4 records per row

    /** @brief The bytes of the counts of a channel */
    constexpr std::size_t COUNT_SIZE = 2;

    /** @brief The microseconds of a second */
    constexpr std::int64_t SECOND_US = 1'000'000;

    /**
     * @brief The rows that ESTIMATED_RECORDS records hold, their samples placed as SamplesPacker
     *        places them. A record also leaves before a row that comes FLUSH_PERIOD or more after
     *        its first row, as the manager sends it
     * @param groups The groups; in each row, one sample of each that is due, in their order
     * @param fastest The highest rate of the groups, above 0: a row per period of it
     * @return The whole rows, the one cut by the end not counted; when the first row is not whole,
     *         the share of its samples that are placed
     */
    float rowsPlaced(std::span<const GroupLoad> groups, std::uint32_t fastest)
    {
        const std::size_t laterTimeSize =
            detail::varintSize(detail::zigzag(SECOND_US / static_cast<std::int64_t>(fastest)));
        // The rows are one period apart: the first one FLUSH_PERIOD or more after the first row
        // of a record is this many rows after it. Counted in whole rows, a period that is not a
        // whole number of microseconds adds up with no error
        const std::int64_t flushUs =
            std::chrono::duration_cast<std::chrono::microseconds>(FLUSH_PERIOD).count();
        const std::int64_t flushRows =
            ((flushUs * static_cast<std::int64_t>(fastest)) + SECOND_US - 1) / SECOND_US;
        std::int64_t age = 0;    // the rows from the first row of the record to the one being made
        std::uint32_t rows = 0;  // the rows whole
        std::size_t placed = 0;  // the samples
        std::size_t records = 0; // the records complete
        std::size_t closedSize = 0; // the rows of the record before the one being made
        std::size_t timeSize = 1;   // the time of the row being made, the first of a record
        std::size_t countsSize = 0; // the counts of the row being made
        std::uint32_t mask = 0;     // the groups of the row being made
        while (true)
        {
            if (closedSize > 0 && age >= flushRows)
            {
                if (++records == ESTIMATED_RECORDS)
                {
                    return static_cast<float>(rows);
                }
                closedSize = 0;
                timeSize = 1;
                age = 0;
            }
            for (const GroupLoad &group : groups)
            {
                // Not due: its rate has no new period in this row. Every group is due in row 0
                if (group.hz == 0 || (rows * group.hz) % fastest >= group.hz)
                {
                    continue;
                }
                const std::uint32_t bit = 1U << group.index;
                const std::size_t sampleSize = COUNT_SIZE * group.channels;
                const std::size_t rowSize =
                    timeSize + detail::varintSize(mask | bit) + countsSize + sampleSize;
                if (closedSize + rowSize > ROWS_SIZE)
                {
                    if (++records == ESTIMATED_RECORDS)
                    {
                        if (rows > 0)
                        {
                            return static_cast<float>(rows);
                        }
                        const auto on = std::ranges::count_if(groups, [](const GroupLoad &load) {
                            return load.hz != 0;
                        });
                        return static_cast<float>(placed) / static_cast<float>(on);
                    }
                    closedSize = 0;
                    timeSize = 1;
                    countsSize = 0;
                    mask = 0;
                    age = 0;
                }
                mask |= bit;
                countsSize += sampleSize;
                ++placed;
            }
            closedSize += timeSize + detail::varintSize(mask) + countsSize;
            timeSize = laterTimeSize;
            countsSize = 0;
            mask = 0;
            ++age;
            ++rows;
        }
    }

} // namespace

std::optional<float> estimateSecondsHeld(std::span<const GroupLoad> groups, std::size_t slots)
{
    std::uint32_t fastest = 0;
    for (const GroupLoad &group : groups)
    {
        fastest = std::max<std::uint32_t>(fastest, group.hz);
    }
    if (fastest == 0)
    {
        return std::nullopt;
    }
    const float rowsPerRecord = rowsPlaced(groups, fastest) / static_cast<float>(ESTIMATED_RECORDS);
    return static_cast<float>(slots) * rowsPerRecord / static_cast<float>(fastest);
}

} // namespace quadrille::telemetry
