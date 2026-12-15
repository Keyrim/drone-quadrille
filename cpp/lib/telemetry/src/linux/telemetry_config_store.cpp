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
#include "telemetry/linux/ground_config.hpp"
#include "telemetry/utilities/telemetry_path.hpp"

#include <algorithm>
#include <cstddef>
#include <iterator>
#include <mutex>
#include <set>
#include <string>
#include <system_error>
#include <thread>
#include <utility>
#include <vector>

namespace quadrille::telemetry
{

TelemetryConfigStore::TelemetryConfigStore(datalink::DatalinkManager &datalink,
                                           diag::DiagManager &diag,
                                           datalink::ReliableSenderStorage storage)
    : m_logger(diag.createLogger("telemetry")),
      m_sender(datalink, storage),
      m_watch(datalink.watchNodes<&TelemetryConfigStore::onDroneAppeared,
                                  &TelemetryConfigStore::onDroneLost>(
          *this, datalink::NodeType::FLIGHT_CONTROLLER))
{
    // std::thread throws when the OS cannot make a thread (CPP-5): logged, the drones pending are
    // then retried at the next set() or appearance only.
    try
    {
        m_thread = std::thread{[this] { run(); }};
    }
    catch (const std::system_error &error)
    {
        m_logger.error() << "no thread to retry the drones that are full: " << error.what();
    }
}

TelemetryConfigStore::~TelemetryConfigStore()
{
    stop();
}

void TelemetryConfigStore::stop()
{
    {
        const std::scoped_lock guard{m_mutex};
        m_stopping = true;
    }
    m_wakeUp.notify_one();
    if (m_thread.joinable())
    {
        m_thread.join();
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

void TelemetryConfigStore::run()
{
    std::unique_lock lock{m_mutex};
    // The period is real time of the laptop, not the clocks of the program.
    while (!m_wakeUp.wait_for(lock, CONFIG_RETRY_PERIOD, [this] { return m_stopping; }))
    {
        lock.unlock();
        retryPending();
        lock.lock();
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
