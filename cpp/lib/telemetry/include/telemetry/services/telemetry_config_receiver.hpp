#pragma once

#include "datalink/models/reliable_receive_state.hpp"
#include "datalink/services/reliable_receiver.hpp"
#include "datalink/types/node_id.hpp"
#include "datalink/types/take_result.hpp"
#include "diag/services/logger.hpp"
#include "telemetry.pb.h"

#include <span>

namespace quadrille::datalink
{
class DatalinkManager;
} // namespace quadrille::datalink

namespace quadrille::diag
{
class DiagManager;
} // namespace quadrille::diag

namespace quadrille::telemetry
{

class TelemetryManager;

/**
 * @brief Gives the parts of a configuration that the backend sends, through the reliable
 *        delivery, to the manager of telemetry
 * @note Each part is given in the thread of datalink, then acknowledged to the backend. Made at
 *       start-up, once datalink is started. Not destroyed while its manager is started, nor
 *       after it: the thread of datalink calls it.
 */
class TelemetryConfigReceiver
{
  public:
    /**
     * @brief Constructor: receives the parts
     * @param datalink Where the parts come from; must outlive the receiver
     * @param telemetry The manager that applies them; must outlive the receiver
     * @param diag The logs, which gives the logger `telemetry`; must outlive the receiver
     * @param streams The places of the streams, one per node that may send a configuration (see
     *                ReliableReceiverBuffers); must outlive the receiver
     */
    TelemetryConfigReceiver(datalink::DatalinkManager &datalink,
                            TelemetryManager &telemetry,
                            diag::DiagManager &diag,
                            std::span<datalink::ReliableReceiveState> streams);

  private:
    /**
     * @brief Give a part to the manager, in the thread of datalink
     * @param source The node that sent it
     * @param part The part
     * @return Always OK: a part from a node that is not a backend is logged and taken
     */
    datalink::TakeResult onConfig(datalink::NodeId source, const telemetry_Config &part);

  private:
    datalink::DatalinkManager &m_datalink;
    TelemetryManager &m_telemetry;
    diag::Logger m_logger;
    datalink::ReliableReceiver m_config;
};

} // namespace quadrille::telemetry
