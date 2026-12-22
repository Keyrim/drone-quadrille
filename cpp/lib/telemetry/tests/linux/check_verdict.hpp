#pragma once

#include "telemetry/linux/abs_telemetry_writer.hpp"
#include "telemetry/linux/ground_row.hpp"
#include "telemetry/linux/start_info.hpp"

#include <array>
#include <cstdint>
#include <map>
#include <mutex>
#include <optional>
#include <span>
#include <vector>

namespace quadrille::telemetry
{

/**
 * @brief Checks every row the ground writes of the groups of the check, CheckGroups, against the
 *        rates of the configuration of the row, as the drone described them
 * @note Writes nothing: it keeps the rows of one start of one drone, the first opened; another
 *       start is refused, and counted. The rows of a configuration wait until its rates come;
 *       report() checks every row kept, in any order. The times a group publishes are those of
 *       its natural rate from a whole second, as CheckGroups publishes them. Called from any
 *       thread: a mutex guards it.
 */
class CheckVerdict final : public AbsTelemetryWriter
{
  public:
    /** @brief What the rows tell, since the start was opened */
    struct Report
    {
        std::uint32_t rows{}; ///< The rows written
        /** @brief The counts not equal to expectedCount(), and one for each sample whose counts
         *         are not as many as the channels of its group */
        std::uint32_t wrongValues{};
        /** @brief The samples at a time their rate does not keep: at the natural rate, a time
         *         it is not published; below, but the first of the configuration, not the first
         *         of its period; or of a group off */
        std::uint32_t wrongTimes{};
        std::uint32_t twice{}; ///< The samples of a group at a time it already has
        /** @brief The times two groups at the same applied rate are in two rows */
        std::uint32_t apart{};
        std::uint32_t rowsWhileOff{}; ///< The rows of a configuration with every group off
        /** @brief The times a rate keeps, between the first and the last sample of the group in
         *         its configuration, with no sample */
        std::uint32_t missing{};
        std::uint32_t lost{};      ///< The sum of the column `lost`
        std::uint32_t unchecked{}; ///< The rows of a configuration whose rates never came
        std::uint32_t starts{};    ///< The starts opened: the first is checked, the others refused
        /** @brief One start, every count 0 but `rows` and `lost`, and `missing` equal to `lost` */
        bool passed{};
    };

  public:
    /**
     * @brief Keep the groups of the start, the first one; refuse another
     * @param start The start
     * @return OK for the first start, FAILED for another, whose rows are then not written
     */
    [[nodiscard]] WriteResult open(const StartInfo &start) override;

    /** @copydoc AbsTelemetryWriter::onConfig() */
    void onConfig(std::uint32_t config, std::span<const std::uint16_t> appliedHz) override;

    /**
     * @brief Keep a row, checked by report()
     * @param row The row
     * @return OK
     */
    [[nodiscard]] WriteResult write(const GroundRow &row) override;

    /** @brief Nothing: the rows stay, for report() */
    void close() override;

    /**
     * @brief Check every row kept
     * @return What they tell
     */
    [[nodiscard]] Report report() const;

    /**
     * @brief Get the rates of the groups of the check under the last configuration described
     * @return The rates of check.fast, check.wide, check.slow, under the configuration of the
     *         greatest number; none before one is described, or when the start lacks a group
     */
    [[nodiscard]] std::optional<std::array<std::uint16_t, 3>> lastApplied() const;

  private:
    /** @brief Check the times of the samples of a group under a configuration; the lock held
     *  @param config The configuration, described
     *  @param group The index of the group
     *  @param times The times of its samples, sorted here
     *  @param report Where the wrong times and the missing ones are counted */
    void checkTimes(std::uint32_t config,
                    std::uint8_t group,
                    std::vector<std::int64_t> &times,
                    Report &report) const;

    /** @brief Check the rows of one time: no group twice, and the groups of one rate in one
     *         row; the lock held
     *  @param rows The rows of the time
     *  @param report Where the samples twice and the groups apart are counted */
    void checkRowsOfATime(std::span<const GroundRow *const> rows, Report &report) const;

  private:
    mutable std::mutex m_mutex;      ///< Guards what follows
    std::uint32_t m_starts{0};       ///< The starts opened
    std::vector<GroupInfo> m_groups; ///< The groups of the start checked, by index
    /** @brief The rates each configuration applied, by number, then by index of group */
    std::map<std::uint32_t, std::vector<std::uint16_t>> m_configs;
    std::vector<GroundRow> m_rows; ///< The rows written, in their order
};

} // namespace quadrille::telemetry
