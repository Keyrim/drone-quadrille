#pragma once

#include "telemetry/constants/telemetry_constants.hpp"
#include "telemetry/services/samples_packer.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

namespace quadrille::telemetry
{

/** @brief A row read from a block: the samples that follow each other with one time, and no group
 *         twice */
struct DecodedRow
{
    std::int64_t timeUs{}; ///< The logical time of the row, in microseconds
    std::uint32_t mask{};  ///< Bit i: the group of index i is in it
    /** @brief The counts of the groups of the mask, one after the other */
    std::array<std::int16_t, SAMPLE_BLOCK_SIZE / CHANNEL_COUNT_SIZE> counts{};
    std::array<std::uint16_t, MAX_GROUPS> first{};   ///< Where the counts of each group start
    std::array<std::uint8_t, MAX_GROUPS> channels{}; ///< How many counts each group has

    /**
     * @brief Get the counts of a group
     * @param group The index of the group
     * @return Its counts, valid as long as this row is not changed; empty for a group that is not
     *         in the mask
     */
    [[nodiscard]] std::span<const std::int16_t> countsOf(std::size_t group) const;
};

/** @brief Reads the rows of a block of samples that SamplesPacker wrote, one after the other */
class SamplesReader
{
  public:
    /** @brief The result of next() */
    enum class ReadResult : std::uint8_t
    {
        OK,           ///< One row was read
        END,          ///< No row is left; also the answer after an error
        MALFORMED,    ///< The block is not of the format, or ends in the middle of a sample
        UNKNOWN_GROUP ///< A sample is of a group whose channels are not known
    };

    /**
     * @brief Start reading a block: its header is read at once
     * @param block The bytes of the block, which outlive the reader
     * @param channelsOfGroup The channels of the group of index i; 0 for a group not known.
     * Outlives the reader
     */
    SamplesReader(std::span<const std::uint8_t> block,
                  std::span<const std::uint8_t> channelsOfGroup);

    /** @brief Tell whether the block has the format known and a whole header @return Whether */
    [[nodiscard]] bool isValid() const;

    /** @brief Get what the block says of its samples @return Its header; zeros when it is not valid
     */
    [[nodiscard]] const SamplesPacker::Header &header() const;

    /** @brief Read the next row @param row The row read when the result is OK @return The result */
    [[nodiscard]] ReadResult next(DecodedRow &row);

  private:
    std::span<const std::uint8_t> m_block;           ///< The block
    std::span<const std::uint8_t> m_channelsOfGroup; ///< The channels of each group
    SamplesPacker::Header m_header;                  ///< What the block says of its samples
    bool m_isValid{};                                ///< The header was read
    std::size_t m_position{};                        ///< Where the next sample starts
    std::int64_t m_timeUs{};                         ///< The time of the sample read last
};

} // namespace quadrille::telemetry
