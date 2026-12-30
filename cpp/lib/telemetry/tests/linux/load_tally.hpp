#pragma once

#include "load_groups.hpp"

#include "telemetry/linux/abs_telemetry_writer.hpp"
#include "telemetry/linux/abs_telemetry_writer_factory.hpp"
#include "telemetry/linux/ground_row.hpp"
#include "telemetry/linux/start_info.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <span>

namespace quadrille::telemetry
{

/**
 * @brief Counts what the ground receives of LoadGroups, and checks each value and that no
 *        millisecond of a group is missing
 * @note It makes the writers of the starts, which all count here. Every method is called from any
 *       thread. It must outlive its writers.
 */
class LoadTally final : public AbsTelemetryWriterFactory
{
  public:
    /** @brief What was counted since the start */
    struct Report
    {
        std::uint64_t countBytes{};  ///< The bytes of the counts of the load, two each
        std::uint64_t samples{};     ///< The samples of the load
        std::uint32_t lost{};        ///< The samples the drone says it lost
        std::uint32_t missing{};     ///< The samples that lack between two that came
        std::uint32_t wrongValues{}; ///< The counts that are not loadCount()
        std::uint32_t groupsOn{};    ///< The groups of the load the drone says are on
    };

  public:
    /** @copydoc AbsTelemetryWriterFactory::make() */
    [[nodiscard]] std::unique_ptr<AbsTelemetryWriter> make() override;

    /** @brief Get what was counted @return The counts since the start */
    [[nodiscard]] Report report() const;

  private:
    /** @brief The writer of a start, which counts in the tally */
    class Writer;

    /** @brief Find the groups of the load among those of a start */
    void open(const StartInfo &start);

    /** @brief Keep how many groups of the load are on */
    void onConfig(std::span<const std::uint16_t> appliedHz);

    /** @brief Count and check the samples of a row */
    void add(const GroundRow &row);

  private:
    /** @brief A group of the load, as the ground sees it */
    struct Seen
    {
        std::optional<std::uint8_t> index; ///< Its index in the start
        std::int64_t lastUs{};             ///< The time of its last sample
        std::uint32_t config{};            ///< The configuration of its last sample; 0 before any
    };

    mutable std::mutex m_mutex;
    std::array<Seen, LoadGroups::GROUPS> m_seen;
    Report m_report;
};

} // namespace quadrille::telemetry
