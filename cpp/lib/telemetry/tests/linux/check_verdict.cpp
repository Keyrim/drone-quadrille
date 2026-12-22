#include "check_verdict.hpp"

#include "check_groups.hpp"

#include "telemetry/linux/abs_telemetry_writer.hpp"
#include "telemetry/linux/ground_row.hpp"
#include "telemetry/linux/start_info.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <iterator>
#include <map>
#include <mutex>
#include <optional>
#include <set>
#include <span>
#include <string_view>
#include <utility>
#include <vector>

namespace quadrille::telemetry
{

namespace
{

    constexpr std::int64_t MICROSECONDS_PER_SECOND = 1'000'000;

    /** @brief The paths of the groups of the check, in the order of lastApplied() */
    constexpr std::array<std::string_view, 3> CHECK_PATHS{
        CheckGroups::FAST_PATH, CheckGroups::WIDE_PATH, CheckGroups::SLOW_PATH};

    /** @brief The quotient rounded down, so that a negative time falls in its period */
    std::int64_t floorDivide(std::int64_t value, std::int64_t divisor)
    {
        std::int64_t quotient = value / divisor;
        if (value % divisor < 0)
        {
            --quotient;
        }
        return quotient;
    }

    /**
     * @brief Count the wrong values of a sample of a group
     * @return The counts not equal to expectedCount(); 1 for a sample whose counts are not as
     *         many as the channels of its group, which are then not compared
     */
    std::uint32_t wrongValuesOf(const GroupInfo &group,
                                std::span<const std::int16_t> counts,
                                std::int64_t timeUs)
    {
        if (counts.size() != group.channels.size())
        {
            return 1;
        }
        std::uint32_t wrong = 0;
        for (std::size_t channel = 0; channel < counts.size(); ++channel)
        {
            if (counts[channel] != expectedCount(group.path, channel, timeUs))
            {
                ++wrong;
            }
        }
        return wrong;
    }

    /**
     * @brief The times of the samples a group publishes, and those its rate keeps
     * @note The verdict computes, from the time of a sample, the period of the rate it falls in,
     *       as SampleGate does, to check it.
     */
    class TimeRule
    {
      public:
        /**
         * @brief Constructor
         * @param naturalHz The rate at which the group is published, from a whole second; not 0
         * @param appliedHz The rate applied to it; not 0
         */
        TimeRule(std::uint16_t naturalHz, std::uint16_t appliedHz)
            : m_stepUs(MICROSECONDS_PER_SECOND / naturalHz),
              m_naturalHz(naturalHz),
              m_appliedHz(appliedHz)
        {
        }

        /** @brief The time between two samples published, in microseconds */
        [[nodiscard]] std::int64_t stepUs() const
        {
            return m_stepUs;
        }

        /** @brief Whether the group publishes a sample at a time */
        [[nodiscard]] bool published(std::int64_t timeUs) const
        {
            return timeUs - (floorDivide(timeUs, m_stepUs) * m_stepUs) == 0;
        }

        /** @brief Whether the rate keeps the sample published at a time: every one at the natural
         *         rate, below the first of each period, the sample before it in another */
        [[nodiscard]] bool keeps(std::int64_t timeUs) const
        {
            if (!published(timeUs))
            {
                return false;
            }
            return m_appliedHz >= m_naturalHz || periodOf(timeUs) != periodOf(timeUs - m_stepUs);
        }

      private:
        /** @brief The index of the period of the applied rate a time falls in, counted from the
         *         time zero: floor(time * hz / 1 s), without overflow */
        [[nodiscard]] std::int64_t periodOf(std::int64_t timeUs) const
        {
            const std::int64_t seconds = floorDivide(timeUs, MICROSECONDS_PER_SECOND);
            const std::int64_t rest = timeUs - (seconds * MICROSECONDS_PER_SECOND);
            return (seconds * m_appliedHz) + ((rest * m_appliedHz) / MICROSECONDS_PER_SECOND);
        }

        std::int64_t m_stepUs;
        std::int64_t m_naturalHz;
        std::int64_t m_appliedHz;
    };

} // namespace

AbsTelemetryWriter::WriteResult CheckVerdict::open(const StartInfo &start)
{
    const std::scoped_lock lock{m_mutex};
    ++m_starts;
    if (m_starts > 1)
    {
        return WriteResult::FAILED;
    }
    m_groups = start.groups;
    return WriteResult::OK;
}

void CheckVerdict::onConfig(std::uint32_t config, std::span<const std::uint16_t> appliedHz)
{
    const std::scoped_lock lock{m_mutex};
    m_configs.insert_or_assign(config,
                               std::vector<std::uint16_t>{appliedHz.begin(), appliedHz.end()});
}

AbsTelemetryWriter::WriteResult CheckVerdict::write(const GroundRow &row)
{
    const std::scoped_lock lock{m_mutex};
    m_rows.push_back(row);
    return WriteResult::OK;
}

void CheckVerdict::close()
{
}

CheckVerdict::Report CheckVerdict::report() const
{
    const std::scoped_lock lock{m_mutex};
    Report report;
    report.starts = m_starts;
    report.rows = static_cast<std::uint32_t>(m_rows.size());

    // The times of each group under each configuration, and the rows of each time
    std::map<std::pair<std::uint32_t, std::uint8_t>, std::vector<std::int64_t>> times;
    std::map<std::int64_t, std::vector<const GroundRow *>> rowsAt;
    for (const GroundRow &row : m_rows)
    {
        report.lost += row.lost;
        rowsAt[row.timeUs].push_back(&row);
        const auto rates = m_configs.find(row.config);
        if (rates == m_configs.end())
        {
            ++report.unchecked;
            continue;
        }
        if (std::ranges::all_of(rates->second, [](std::uint16_t hz) { return hz == 0; }))
        {
            ++report.rowsWhileOff;
        }
        for (const auto &[group, counts] : row.samples)
        {
            if (group >= m_groups.size() || group >= rates->second.size())
            {
                ++report.wrongTimes; // a group the drone did not describe: never kept
                continue;
            }
            const GroupInfo &info = m_groups.at(group);
            report.wrongValues += wrongValuesOf(info, counts, row.timeUs);
            times[{row.config, group}].push_back(row.timeUs);
        }
    }
    for (auto &[key, groupTimes] : times)
    {
        checkTimes(key.first, key.second, groupTimes, report);
    }
    for (const auto &[timeUs, rows] : rowsAt)
    {
        checkRowsOfATime(rows, report);
    }

    report.passed = report.starts == 1 && report.unchecked == 0 && report.wrongValues == 0 &&
                    report.wrongTimes == 0 && report.twice == 0 && report.apart == 0 &&
                    report.rowsWhileOff == 0 && report.missing == report.lost;
    return report;
}

void CheckVerdict::checkTimes(std::uint32_t config,
                              std::uint8_t group,
                              std::vector<std::int64_t> &times,
                              Report &report) const
{
    const std::uint16_t applied = m_configs.at(config).at(group);
    const std::uint16_t natural = m_groups.at(group).naturalHz;
    if (applied == 0 || natural == 0)
    {
        report.wrongTimes += static_cast<std::uint32_t>(times.size());
        return;
    }
    std::ranges::sort(times);
    const TimeRule rule{natural, applied};
    // The first sample of a group in a configuration is kept whatever its period: a new rate
    // starts the periods of the gate again
    const std::int64_t first = times.front();
    for (const std::int64_t timeUs : times)
    {
        if (!rule.published(timeUs) || (timeUs != first && !rule.keeps(timeUs)))
        {
            ++report.wrongTimes;
        }
    }
    const std::int64_t step = rule.stepUs();
    for (std::int64_t timeUs = (floorDivide(first, step) + 1) * step; timeUs < times.back();
         timeUs += step)
    {
        if (rule.keeps(timeUs) && !std::ranges::binary_search(times, timeUs))
        {
            ++report.missing;
        }
    }
}

void CheckVerdict::checkRowsOfATime(std::span<const GroundRow *const> rows, Report &report) const
{
    if (rows.size() < 2)
    {
        return;
    }
    std::map<std::uint8_t, std::uint32_t> samples;              // the rows of each group
    std::map<std::uint16_t, std::set<const GroundRow *>> rated; // the rows of each rate
    for (const GroundRow *row : rows)
    {
        const auto rates = m_configs.find(row->config);
        for (const auto &[group, counts] : row->samples)
        {
            ++samples[group];
            if (rates != m_configs.end() && group < rates->second.size() &&
                rates->second.at(group) != 0)
            {
                rated[rates->second.at(group)].insert(row);
            }
        }
    }
    for (const auto &[group, count] : samples)
    {
        report.twice += count - 1;
    }
    report.apart += static_cast<std::uint32_t>(
        std::ranges::count_if(rated, [](const auto &rate) { return rate.second.size() > 1; }));
}

std::optional<std::array<std::uint16_t, 3>> CheckVerdict::lastApplied() const
{
    const std::scoped_lock lock{m_mutex};
    if (m_configs.empty())
    {
        return std::nullopt;
    }
    const std::vector<std::uint16_t> &rates = std::prev(m_configs.end())->second;
    std::array<std::uint16_t, 3> applied{};
    for (std::size_t i = 0; i < CHECK_PATHS.size(); ++i)
    {
        const auto group = std::ranges::find(m_groups, CHECK_PATHS.at(i), &GroupInfo::path);
        const auto index = static_cast<std::size_t>(std::distance(m_groups.begin(), group));
        if (group == m_groups.end() || index >= rates.size())
        {
            return std::nullopt;
        }
        applied.at(i) = rates.at(index);
    }
    return applied;
}

} // namespace quadrille::telemetry
