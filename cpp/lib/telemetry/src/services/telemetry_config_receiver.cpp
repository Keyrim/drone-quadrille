#include "telemetry/services/telemetry_config_receiver.hpp"

#include "datalink/models/reliable_receive_state.hpp"
#include "datalink/services/datalink_manager.hpp"
#include "datalink/types/node_id.hpp"
#include "datalink/types/node_type.hpp"
#include "datalink/types/take_result.hpp"
#include "diag/services/diag_manager.hpp"
#include "telemetry.pb.h"
#include "telemetry/services/telemetry_manager.hpp"

#include <optional>
#include <span>

namespace quadrille::telemetry
{

TelemetryConfigReceiver::TelemetryConfigReceiver(datalink::DatalinkManager &datalink,
                                                 TelemetryManager &telemetry,
                                                 diag::DiagManager &diag,
                                                 std::span<datalink::ReliableReceiveState> streams)
    : m_datalink(datalink),
      m_telemetry(telemetry),
      m_logger(diag.createLogger("telemetry")),
      m_config(datalink.receiveReliable<telemetry_Config, &TelemetryConfigReceiver::onConfig>(
          *this, streams))
{
}

datalink::TakeResult TelemetryConfigReceiver::onConfig(datalink::NodeId source,
                                                       const telemetry_Config &part)
{
    const std::optional<datalink::NodeType> type = m_datalink.typeOf(source);
    if (type != datalink::NodeType::BACKEND)
    {
        m_logger.warning() << "a configuration from a node that is not a backend, dropped: node "
                           << static_cast<unsigned>(source);
        return datalink::TakeResult::OK;
    }
    m_telemetry.takeConfigPart(part);
    return datalink::TakeResult::OK;
}

} // namespace quadrille::telemetry
