#pragma once

#include "telemetry.pb.h"
#include "telemetry/constants/telemetry_constants.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

namespace quadrille::telemetry
{

/** @brief A row read from a record */
struct DecodedRow
{
    std::int64_t timeUs{}; ///< The logical time of the row, in microseconds
    std::uint32_t mask{};  ///< Bit i: the group of index i is in it
    /** @brief The counts of the groups of the mask, one after the other */
    std::array<std::int16_t, ROWS_SIZE / 2> counts{};
    std::array<std::uint8_t, MAX_GROUPS> first{};    ///< Where the counts of each group start
    std::array<std::uint8_t, MAX_GROUPS> channels{}; ///< How many counts each group has

    /**
     * @brief Get the counts of a group
     * @param group The index of the group
     * @return Its counts, valid as long as this row is not changed; empty for a group that is not
     *         in the mask
     */
    [[nodiscard]] std::span<const std::int16_t> countsOf(std::size_t group) const;
};

/** @brief Reads the rows of a record of telemetry.Samples, one after the other */
class SamplesReader
{
  public:
    /** @brief The result of next() */
    enum class ReadResult : std::uint8_t
    {
        OK,           ///< One row was read
        END,          ///< No row is left; also the answer after an error
        TRUNCATED,    ///< The rows end in the middle of a row
        UNKNOWN_GROUP ///< A row holds a group whose channels are not known
    };

    /**
     * @brief Start reading a record
     * @param record The record, which outlives the reader
     * @param channelsOfGroup The channels of the group of index i; 0 for a group not known.
     * Outlives the reader
     */
    SamplesReader(const telemetry_Samples &record, std::span<const std::uint8_t> channelsOfGroup);

    /** @brief Read the next row @param row The row read when the result is OK @return The result */
    [[nodiscard]] ReadResult next(DecodedRow &row);

  private:
    const telemetry_Samples &m_record;               ///< The record
    std::span<const std::uint8_t> m_channelsOfGroup; ///< The channels of each group
    std::size_t m_position{};                        ///< Where the next row starts in the rows
    std::int64_t m_timeUs;                           ///< The time of the row read last
};

} // namespace quadrille::telemetry
