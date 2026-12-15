#include "telemetry/services/telemetry_tree.hpp"

#include "telemetry/constants/telemetry_constants.hpp"
#include "telemetry/models/rate_entry.hpp"
#include "telemetry/services/abs_sample_sink.hpp"
#include "telemetry/services/abs_telemetry_driver.hpp"
#include "telemetry/services/telemetry_group.hpp"
#include "telemetry/services/telemetry_node.hpp"
#include "telemetry/utilities/telemetry_path.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string_view>

namespace quadrille::telemetry
{

namespace
{

    constexpr std::string_view ROOT_PATH = "root";

    /** @brief How deep a path is: `root` is 0, `imu` 1, `imu.gyro` 2 */
    std::size_t depthOf(std::string_view path)
    {
        if (path == ROOT_PATH)
        {
            return 0;
        }
        return static_cast<std::size_t>(std::ranges::count(path, '.')) + 1;
    }

} // namespace

TelemetryTree::TelemetryTree(diag::Logger &logger, AbsSampleSink &sink, AbsTelemetryDriver &driver)
    : m_logger(logger),
      m_sink(sink),
      m_driver(driver),
      m_root(*this, nullptr, "root")
{
}

TelemetryNode &TelemetryTree::root()
{
    return m_root;
}

std::size_t TelemetryTree::groupCount() const
{
    m_driver.lock();
    const std::size_t count = m_count;
    m_driver.unlock();
    return count;
}

TelemetryGroup *TelemetryTree::group(std::size_t index)
{
    m_driver.lock();
    const bool exists = index < m_count;
    m_driver.unlock();
    return exists ? m_groups[index] : nullptr;
}

TelemetryTree::AddResult TelemetryTree::addGroup(TelemetryGroup &group, std::uint8_t &index)
{
    AddResult result = AddResult::OK;
    m_driver.lock();
    if (m_closed)
    {
        result = AddResult::CLOSED;
    }
    else if (m_count >= MAX_GROUPS)
    {
        result = AddResult::FULL;
    }
    else
    {
        index = static_cast<std::uint8_t>(m_count);
        m_groups[m_count] = &group;
        ++m_count;
    }
    m_driver.unlock();
    return result;
}

void TelemetryTree::removeGroup(std::uint8_t index)
{
    m_driver.lock();
    m_groups[index] = nullptr;
    m_driver.unlock();
}

TelemetryTree::ApplyOutcome TelemetryTree::applyRates(std::span<const RateEntry> entries)
{
    RatePlan plan;
    planRates(entries, plan);
    m_driver.lock();
    commitRates(plan);
    m_driver.unlock();
    return plan.outcome;
}

void TelemetryTree::commitRates(const RatePlan &plan)
{
    for (std::size_t index = 0; index < plan.count; ++index)
    {
        TelemetryGroup *group = m_groups[index];
        if (group != nullptr)
        {
            group->setAppliedHz(plan.hz[index]);
        }
    }
}

void TelemetryTree::planRates(std::span<const RateEntry> entries, RatePlan &plan)
{
    // Once closed, the groups are never added: the count and the array are read without the lock.
    m_driver.lock();
    m_closed = true;
    const std::size_t count = m_count;
    m_driver.unlock();

    plan = RatePlan{};
    plan.count = count;
    ApplyOutcome &outcome = plan.outcome;
    std::array<char, PATH_SIZE + 1> buffer{};

    for (std::size_t index = 0; index < count; ++index)
    {
        const TelemetryGroup *group = m_groups[index];
        if (group == nullptr)
        {
            continue;
        }
        const std::string_view path = group->node().path(buffer);
        const RateEntry *deepest = nullptr;
        for (const RateEntry &entry : entries)
        {
            if (pathFollows(path, entry.path) &&
                (deepest == nullptr || depthOf(entry.path) >= depthOf(deepest->path)))
            {
                deepest = &entry;
            }
        }
        const std::uint32_t wanted = deepest == nullptr ? 0U : deepest->hz;
        const auto applied =
            static_cast<std::uint16_t>(std::min<std::uint32_t>(wanted, group->naturalHz()));
        plan.hz[index] = applied;
        if (applied != group->appliedHz())
        {
            outcome.changed = true;
        }
    }

    const std::size_t named = std::min(entries.size(), MAX_CONFIG_ENTRIES);
    for (std::size_t entry = 0; entry < named; ++entry)
    {
        bool found = false;
        for (const TelemetryNode *node = m_firstNode; node != nullptr && !found;
             node = node->m_next)
        {
            const std::string_view path = node->path(buffer);
            found = !path.empty() && path == entries[entry].path;
        }
        if (!found)
        {
            outcome.unknown |= std::uint32_t{1} << entry;
        }
    }
}

} // namespace quadrille::telemetry
