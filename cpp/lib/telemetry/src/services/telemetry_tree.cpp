#include "telemetry/services/telemetry_tree.hpp"

#include "telemetry/constants/telemetry_constants.hpp"
#include "telemetry/models/rate_entry.hpp"
#include "telemetry/services/abs_sample_sink.hpp"
#include "telemetry/services/telemetry_group.hpp"
#include "telemetry/services/telemetry_node.hpp"
#include "telemetry/utilities/telemetry_path.hpp"

#include <act_os/mutex.hpp>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <mutex>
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

TelemetryTree::TelemetryTree(diag::Logger &logger, AbsSampleSink &sink, act::os::Mutex &mutex)
    : m_logger(logger),
      m_sink(sink),
      m_mutex(mutex),
      m_root(*this, nullptr, "root")
{
}

TelemetryNode &TelemetryTree::root()
{
    return m_root;
}

std::size_t TelemetryTree::groupCount() const
{
    const std::lock_guard lock{m_mutex};
    return m_count;
}

TelemetryGroup *TelemetryTree::group(std::size_t index)
{
    bool exists = false;
    {
        const std::lock_guard lock{m_mutex};
        exists = index < m_count;
    }
    return exists ? m_groups[index] : nullptr;
}

TelemetryTree::AddResult TelemetryTree::addGroup(TelemetryGroup &group, std::uint8_t &index)
{
    const std::lock_guard lock{m_mutex};
    if (m_closed)
    {
        return AddResult::CLOSED;
    }
    if (m_count >= MAX_GROUPS)
    {
        return AddResult::FULL;
    }
    index = static_cast<std::uint8_t>(m_count);
    m_groups[m_count] = &group;
    ++m_count;
    return AddResult::OK;
}

void TelemetryTree::removeGroup(std::uint8_t index)
{
    const std::lock_guard lock{m_mutex};
    m_groups[index] = nullptr;
}

TelemetryTree::ApplyOutcome TelemetryTree::applyRates(std::span<const RateEntry> entries)
{
    RatePlan plan;
    planRates(entries, plan);
    {
        const std::lock_guard lock{m_mutex};
        commitRates(plan);
    }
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
    std::size_t count = 0;
    {
        const std::lock_guard lock{m_mutex};
        m_closed = true;
        count = m_count;
    }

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
