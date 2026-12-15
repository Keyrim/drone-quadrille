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
#include <mutex>
#include <set>
#include <string>
#include <utility>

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
                    << " entries, sent to " << m_drones.size() << " drones";
    // A copy: sendTo() may drop a drone from the list.
    const std::vector<datalink::NodeId> drones = m_drones;
    for (const datalink::NodeId drone : drones)
    {
        sendTo(drone);
    }
    return SetResult::OK;
}

GroundConfig TelemetryConfigStore::current() const
{
    const std::scoped_lock guard{m_mutex};
    return m_config;
}

void TelemetryConfigStore::onDroneAppeared(datalink::NodeId node)
{
    const std::scoped_lock guard{m_mutex};
    if (std::ranges::find(m_drones, node) == m_drones.end())
    {
        m_drones.push_back(node);
    }
    sendTo(node);
}

void TelemetryConfigStore::onDroneLost(datalink::NodeId /*node*/)
{
    // The drone stays known: the records held for it go out when it is heard again.
}

void TelemetryConfigStore::sendTo(datalink::NodeId node)
{
    if (m_number == 0)
    {
        return; // nothing set yet
    }
    for (const telemetry_Config &part : splitConfig(m_config, m_number))
    {
        const datalink::ReliableSendResult result = m_sender.send(node, part);
        if (result == datalink::ReliableSendResult::UNKNOWN_NODE)
        {
            std::erase(m_drones, node);
            return;
        }
        if (result != datalink::ReliableSendResult::OK)
        {
            m_logger.warning() << "configuration " << m_number << " not sent to node "
                               << static_cast<unsigned long long>(node) << ": part " << part.part
                               << " dropped";
            return;
        }
    }
}

} // namespace quadrille::telemetry
