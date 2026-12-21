#include "telemetry/linux/telemetry_config_store.hpp"

#include "datalink/models/reliable_sender_storage.hpp"
#include "datalink/services/datalink_manager.hpp"
#include "datalink/services/reliable_sender_base.hpp"
#include "datalink/types/node_id.hpp"
#include "datalink/types/node_type.hpp"
#include "diag/services/diag_manager.hpp"
#include "telemetry.pb.h"
#include "telemetry/constants/telemetry_constants.hpp"
#include "telemetry/linux/config_parts.hpp"
#include "telemetry/linux/config_store_event.hpp"
#include "telemetry/linux/ground_config.hpp"
#include "telemetry/utilities/telemetry_path.hpp"
#include "time/types/clocks.hpp"

#include <act_ao/abs_active_object.hpp>
#include <act_os/assert.hpp>
#include <act_timer/timer.hpp>

#include <algorithm>
#include <atomic>
#include <cstddef>
#include <iterator>
#include <mutex>
#include <set>
#include <string>
#include <utility>
#include <variant>
#include <vector>

namespace quadrille::telemetry
{

TelemetryConfigStore::TelemetryConfigStore(time::Clocks clocks,
                                           datalink::DatalinkManager &datalink,
                                           diag::DiagManager &diag,
                                           act::ao::AbsActiveObject<ConfigStoreEvent> &events,
                                           datalink::ReliableSenderStorage storage)
    : m_logger(diag.createLogger("telemetry")),
      m_events(events),
      m_sender(datalink, storage),
      m_retry(clocks.system, [this](act::timer::Timer::StartId start) { postRetryDue(start); }),
      m_watch(datalink.watchNodes<&TelemetryConfigStore::onDroneAppeared,
                                  &TelemetryConfigStore::onDroneLost>(
          *this, datalink::NodeType::FLIGHT_CONTROLLER))
{
    // Out of the assertion, whose condition a build without assertions does not evaluate.
    [[maybe_unused]] const bool isAccepted = m_events.postEvent(ConfigStoreStart{});
    ACT_OS_ASSERT(isAccepted && "the queue of the store is empty before its start");
}

void TelemetryConfigStore::stop()
{
    m_retry.stop();
}

void TelemetryConfigStore::handle(const ConfigStoreEvent &event)
{
    std::visit([this](const auto &message) { take(message); }, event);
}

void TelemetryConfigStore::postRetryDue(act::timer::Timer::StartId start)
{
    // A wake-up: one at most waits, and its retry takes the drones pending when it runs.
    if (m_retryDueWaits.exchange(true, std::memory_order_acq_rel))
    {
        return;
    }
    if (!m_events.postEvent(ConfigRetryDue{start}))
    {
        // Refused, and counted by the object: the next retry due is posted.
        m_retryDueWaits.exchange(false, std::memory_order_acq_rel);
    }
}

void TelemetryConfigStore::take(const ConfigStoreStart & /*start*/)
{
    m_retry.startPeriodic(CONFIG_RETRY_PERIOD);
}

void TelemetryConfigStore::take(const ConfigRetryDue &retryDue)
{
    // Cleared first: a retry due from now on is posted.
    m_retryDueWaits.exchange(false, std::memory_order_acq_rel);
    // A call that a pass of the timers had taken when the timer was stopped.
    if (m_retry.isCurrent(retryDue.start))
    {
        retryPending();
    }
}

TelemetryConfigStore::SetResult TelemetryConfigStore::set(GroundConfig config)
{
    if (config.entries.size() > MAX_CONFIG_ENTRIES)
    {
        m_logger.error() << "configuration refused: " << config.entries.size()
                         << " entries, at most " << MAX_CONFIG_ENTRIES;
        return SetResult::TOO_MANY;
    }
    std::set<std::string> paths;
    for (const GroundConfigEntry &entry : config.entries)
    {
        if (!isValidPath(entry.path))
        {
            m_logger.error() << "configuration refused: not a valid path: '" << entry.path << "'";
            return SetResult::BAD_PATH;
        }
        if (!paths.insert(entry.path).second)
        {
            m_logger.error() << "configuration refused: '" << entry.path << "' is written twice";
            return SetResult::TWICE;
        }
    }

    const std::scoped_lock guard{m_mutex};
    m_config = std::move(config);
    ++m_number;
    m_logger.info() << "configuration " << m_number << " kept: " << m_config.entries.size()
                    << " entries";
    // A copy: sendTo() may drop a drone from the list.
    std::vector<datalink::NodeId> drones;
    for (const Drone &drone : m_drones)
    {
        if (!drone.lost)
        {
            drones.push_back(drone.id);
        }
    }
    for (const datalink::NodeId drone : drones)
    {
        sendTo(drone, false);
    }
    return SetResult::OK;
}

void TelemetryConfigStore::retryPending()
{
    const std::scoped_lock guard{m_mutex};
    std::vector<datalink::NodeId> drones;
    for (const Drone &drone : m_drones)
    {
        if (drone.pending && !drone.lost)
        {
            drones.push_back(drone.id);
        }
    }
    for (const datalink::NodeId drone : drones)
    {
        sendTo(drone, true);
    }
}

GroundConfig TelemetryConfigStore::current() const
{
    const std::scoped_lock guard{m_mutex};
    return m_config;
}

void TelemetryConfigStore::onDroneAppeared(datalink::NodeId node)
{
    const std::scoped_lock guard{m_mutex};
    auto known = std::ranges::find(m_drones, node, &Drone::id);
    if (known == m_drones.end())
    {
        m_drones.push_back({.id = node});
        known = std::prev(m_drones.end());
    }
    known->lost = false;
    sendTo(node, false);
}

void TelemetryConfigStore::onDroneLost(datalink::NodeId node)
{
    const std::scoped_lock guard{m_mutex};
    const auto known = std::ranges::find(m_drones, node, &Drone::id);
    if (known != m_drones.end())
    {
        // What it was sent stays held by datalink; the current one goes when it appears again.
        known->lost = true;
        known->pending = false;
    }
}

void TelemetryConfigStore::sendTo(datalink::NodeId node, bool resume)
{
    const auto known = std::ranges::find(m_drones, node, &Drone::id);
    if (m_number == 0 || known == m_drones.end())
    {
        return; // nothing set yet
    }
    const std::vector<telemetry_Config> parts = splitConfig(m_config, m_number);
    std::size_t part = resume && known->pending ? known->nextPart : 0;
    known->pending = false;
    for (; part < parts.size(); ++part)
    {
        const datalink::ReliableSendResult result = m_sender.send(node, parts.at(part));
        if (result == datalink::ReliableSendResult::OK)
        {
            continue;
        }
        if (result == datalink::ReliableSendResult::UNKNOWN_NODE)
        {
            m_drones.erase(known);
            return;
        }
        if (result == datalink::ReliableSendResult::FULL)
        {
            // No place yet: retried, from this part, every CONFIG_RETRY_PERIOD.
            known->pending = true;
            known->nextPart = part;
            return;
        }
        m_logger.warning() << "configuration " << m_number << " not sent to node "
                           << static_cast<unsigned long long>(node) << ": part " << part
                           << " dropped";
        return;
    }
}

} // namespace quadrille::telemetry
