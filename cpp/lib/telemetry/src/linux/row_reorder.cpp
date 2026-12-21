#include "telemetry/linux/row_reorder.hpp"

#include "telemetry/linux/ground_row.hpp"

#include <act_os/clock.hpp>

#include <chrono>
#include <cstdint>
#include <utility>
#include <vector>

namespace quadrille::telemetry
{

RowReorder::RowReorder(act::os::Clock::duration window)
    : m_windowUs(static_cast<std::uint64_t>(
          std::chrono::duration_cast<std::chrono::microseconds>(window).count()))
{
}

void RowReorder::add(GroundRow row)
{
    if (!m_hasNewest || row.timeUs > m_newestUs)
    {
        m_newestUs = row.timeUs;
        m_hasNewest = true;
    }
    const std::pair<std::int64_t, std::uint32_t> key{row.timeUs, row.config};
    const auto [held, inserted] = m_rows.try_emplace(key, row);
    if (!inserted)
    {
        for (const auto &[group, counts] : row.samples)
        {
            held->second.samples[group] = counts;
        }
        held->second.lost += row.lost;
    }
}

std::vector<GroundRow> RowReorder::takeReady()
{
    std::vector<GroundRow> ready;
    while (!m_rows.empty())
    {
        const auto oldest = m_rows.begin();
        // The newest time is never below a time held: the difference fits 64 bits unsigned
        const std::uint64_t age = static_cast<std::uint64_t>(m_newestUs) -
                                  static_cast<std::uint64_t>(oldest->first.first);
        if (age < m_windowUs)
        {
            break;
        }
        ready.push_back(std::move(oldest->second));
        m_rows.erase(oldest);
    }
    return ready;
}

std::vector<GroundRow> RowReorder::takeAll()
{
    std::vector<GroundRow> all;
    all.reserve(m_rows.size());
    for (auto &[timeUs, row] : m_rows)
    {
        all.push_back(std::move(row));
    }
    m_rows.clear();
    return all;
}

} // namespace quadrille::telemetry
