#pragma once

#include "datalink/models/reliable_receive_state.hpp"
#include "datalink/services/reliable_receiver.hpp"
#include "datalink/types/node_id.hpp"
#include "datalink/types/take_result.hpp"
#include "log_line.pb.h"

#include <span>

namespace quadrille::datalink
{
class DatalinkManager;
} // namespace quadrille::datalink

namespace quadrille::diag
{

class GroundLogWriter;

/**
 * @brief Writes the lines of the nodes, which their GroundLogSink sends through the reliable
 *        delivery, to the log of the ground
 * @note Each line is written in the thread of datalink, in the order it comes, then acknowledged
 *       to its node: a line acknowledged is in the log.
 * @note Made at start-up, once datalink is started. Not destroyed while its manager is started,
 *       nor after it: the thread of datalink calls it.
 */
class LogReceiver
{
  public:
    /**
     * @brief Constructor: receives the lines
     * @param datalink Where the lines come from; must outlive the receiver
     * @param writer Where the lines are written; must outlive the receiver
     * @param streams The places of the streams, one per node that sends its lines (see
     *                ReliableReceiverBuffers); must outlive the receiver
     */
    LogReceiver(datalink::DatalinkManager &datalink,
                GroundLogWriter &writer,
                std::span<datalink::ReliableReceiveState> streams);

  private:
    /** @brief Write a line of a node, in the thread of datalink; always taken */
    datalink::TakeResult onLine(datalink::NodeId source, const diag_LogLine &line);

  private:
    GroundLogWriter &m_writer;
    datalink::DatalinkManager &m_datalink;
    datalink::ReliableReceiver m_lines;
};

} // namespace quadrille::diag
