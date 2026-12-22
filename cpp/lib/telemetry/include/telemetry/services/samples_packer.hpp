#pragma once

#include "telemetry.pb.h"
#include "telemetry/constants/telemetry_constants.hpp"
#include "telemetry/models/queued_sample.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

namespace quadrille::telemetry
{

/**
 * @brief Packs samples in the rows of a record of telemetry.Samples
 * @note A row is the samples added one after the other with the same time and no group twice; a
 *       sample of another time, or of a group already in the row, closes it. A row may be split
 *       between two records.
 */
class SamplesPacker
{
  public:
    /** @brief The result of add() */
    enum class AddResult : std::uint8_t
    {
        OK,  ///< The sample is in the record
        FULL ///< The sample would not fit: it is not in the record, which is complete as it is
    };

    /**
     * @brief Empty the record, and set its start and its configuration
     * @param start The start of the drone
     * @param config The number of the configuration applied
     */
    void begin(std::uint32_t start, std::uint32_t config);

    /**
     * @brief Add a sample
     * @param sample The sample; its group is below MAX_GROUPS and its counts at most MAX_CHANNELS
     * @return OK, or FULL: the row being made is then closed in the record, which the caller sends
     *         with finish(), then begins another and adds the sample again
     */
    [[nodiscard]] AddResult add(const QueuedSample &sample);

    /** @brief Whether no sample is in the record @return True when there is none */
    [[nodiscard]] bool empty() const;

    /** @brief The samples in the record @return Their count */
    [[nodiscard]] std::uint32_t samples() const;

    /**
     * @brief Close the row being made, set the samples lost, and give the record to send
     * @param lost The samples lost just before this record
     * @return The record, valid until the next begin()
     */
    [[nodiscard]] const telemetry_Samples &finish(std::uint32_t lost);

  private:
    /** @brief Write the row being made in the record */
    void closeRow();

    telemetry_Samples m_record = telemetry_Samples_init_zero; ///< The record, its closed rows
    std::uint32_t m_samples{};                                ///< The samples in the record
    bool m_hasRow{};                                          ///< A row was opened since begin()
    bool m_rowOpen{};                                         ///< A row is being made
    std::int64_t m_rowTimeUs{};                               ///< The time of the open row
    std::int64_t m_previousTimeUs{};                          ///< The time of the row before
    std::uint32_t m_mask{};                                   ///< The groups of the open row
    std::array<std::uint8_t, MAX_GROUPS> m_channels{};        ///< The channels of each group
    std::array<std::uint8_t, MAX_GROUPS> m_first{}; ///< Where the counts of each group start
    /** @brief The counts of the open row, in the order its samples were added */
    std::array<std::int16_t, ROWS_SIZE / 2> m_counts{};
    std::size_t m_countsUsed{}; ///< The counts of the open row
};

} // namespace quadrille::telemetry
