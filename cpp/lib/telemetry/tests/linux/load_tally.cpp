#include "load_tally.hpp"

#include "load_groups.hpp"

#include "telemetry/linux/abs_telemetry_writer.hpp"
#include "telemetry/linux/ground_row.hpp"
#include "telemetry/linux/start_info.hpp"

#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <span>
#include <string>
#include <vector>

namespace quadrille::telemetry
{

class LoadTally::Writer final : public AbsTelemetryWriter
{
  public:
    explicit Writer(LoadTally &tally)
        : m_tally(tally)
    {
    }

    [[nodiscard]] WriteResult open(const StartInfo &start) override
    {
        m_tally.open(start);
        return WriteResult::OK;
    }

    void onConfig(std::uint32_t /*config*/, std::span<const std::uint16_t> appliedHz) override
    {
        m_tally.onConfig(appliedHz);
    }

    [[nodiscard]] WriteResult write(const GroundRow &row) override
    {
        m_tally.add(row);
        return WriteResult::OK;
    }

    void close() override
    {
    }

  private:
    LoadTally &m_tally;
};

std::unique_ptr<AbsTelemetryWriter> LoadTally::make()
{
    return std::make_unique<Writer>(*this);
}

LoadTally::Report LoadTally::report() const
{
    const std::scoped_lock lock{m_mutex};
    return m_report;
}

void LoadTally::open(const StartInfo &start)
{
    const std::scoped_lock lock{m_mutex};
    for (std::size_t load = 0; load < m_seen.size(); ++load)
    {
        m_seen.at(load) = {};
        const std::string path = std::string{"load."} + LoadGroups::NAMES.at(load);
        for (std::size_t index = 0; index < start.groups.size(); ++index)
        {
            if (start.groups[index].path == path)
            {
                m_seen.at(load).index = static_cast<std::uint8_t>(index);
            }
        }
    }
}

void LoadTally::onConfig(std::span<const std::uint16_t> appliedHz)
{
    const std::scoped_lock lock{m_mutex};
    m_report.groupsOn = 0;
    for (const Seen &seen : m_seen)
    {
        if (seen.index.has_value() && *seen.index < appliedHz.size() && appliedHz[*seen.index] != 0)
        {
            ++m_report.groupsOn;
        }
    }
}

void LoadTally::add(const GroundRow &row)
{
    constexpr std::int64_t CYCLE_US = 1000;

    const std::scoped_lock lock{m_mutex};
    m_report.lost += row.lost;
    for (std::size_t load = 0; load < m_seen.size(); ++load)
    {
        Seen &seen = m_seen.at(load);
        const auto found =
            seen.index.has_value() ? row.samples.find(*seen.index) : row.samples.end();
        if (found == row.samples.end())
        {
            continue;
        }
        const std::vector<std::int16_t> &counts = found->second;
        ++m_report.samples;
        m_report.countBytes += counts.size() * sizeof(std::int16_t);
        for (std::size_t channel = 0; channel < counts.size(); ++channel)
        {
            if (counts[channel] != loadCount(load, channel, row.timeUs))
            {
                ++m_report.wrongValues;
            }
        }
        if (seen.config == row.config && row.timeUs > seen.lastUs)
        {
            m_report.missing +=
                static_cast<std::uint32_t>(((row.timeUs - seen.lastUs) / CYCLE_US) - 1);
        }
        seen.config = row.config;
        seen.lastUs = row.timeUs;
    }
}

} // namespace quadrille::telemetry
