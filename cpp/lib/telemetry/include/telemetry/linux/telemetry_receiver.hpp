#pragma once

#include "datalink/models/bulk_block.hpp"
#include "datalink/models/reliable_receive_state.hpp"
#include "datalink/services/bulk_lane.hpp"
#include "datalink/services/node_watch.hpp"
#include "datalink/services/reliable_receiver.hpp"
#include "datalink/types/node_id.hpp"
#include "datalink/types/take_result.hpp"
#include "diag/services/logger.hpp"
#include "telemetry.pb.h"
#include "telemetry/linux/abs_telemetry_writer.hpp"
#include "telemetry/linux/abs_telemetry_writer_factory.hpp"
#include "telemetry/linux/start_stream.hpp"

#include <cstddef>
#include <cstdint>
#include <deque>
#include <map>
#include <memory>
#include <mutex>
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

/**
 * @brief Receives the descriptions of the drones through the reliable delivery, and their blocks of
 *        samples through the bulk lane, and writes their rows, one writer per start of each drone
 * @note A record of a start never seen, for a drone, flushes the stream kept, which closes its
 *       writer, and makes a new one. The last CLOSED_STARTS_KEPT starts closed of a drone are
 *       remembered: a record of one of them is dropped, counted, and logged once per start. A drone
 * lost has its rows held written, and its writer stays open: heard again with the same start, it
 * goes on in the same writer. Every record is taken. The callbacks run in the thread of datalink,
 * flush() in the thread of the program: a mutex guards the streams. Made at start-up, once datalink
 * is started. Not destroyed while its manager runs: the thread of datalink calls it.
 */
class TelemetryReceiver
{
  public:
    /**
     * @brief Constructor: receives the records, and watches the drones
     * @param datalink Where the descriptions come from; must outlive the receiver
     * @param samples The bulk lane of the ground, where the blocks of samples come from; the
     * receiver is given all its blocks. Must outlive the receiver
     * @param diag The logs, which gives the logger `telemetry`; must outlive the receiver
     * @param factory Makes the writer of each start; must outlive the receiver
     * @param descriptionStreams The places of the streams of the descriptions, one per drone
     *                           (see ReliableReceiverBuffers); must outlive the receiver
     */
    TelemetryReceiver(datalink::DatalinkManager &datalink,
                      datalink::BulkLane &samples,
                      diag::DiagManager &diag,
                      AbsTelemetryWriterFactory &factory,
                      std::span<datalink::ReliableReceiveState> descriptionStreams);

    /** @brief Write what is held, and close every writer */
    ~TelemetryReceiver();

    TelemetryReceiver(const TelemetryReceiver &) = delete;
    TelemetryReceiver(TelemetryReceiver &&) = delete;
    TelemetryReceiver &operator=(const TelemetryReceiver &) = delete;
    TelemetryReceiver &operator=(TelemetryReceiver &&) = delete;

  public:
    /**
     * @brief Write every row held of every start, and close the writers
     * @note From the thread of the program, after datalink is stopped. Does nothing more once
     *       done.
     */
    void flush();

    /**
     * @brief Count the records dropped because their start was closed
     * @return The records, from any thread
     */
    [[nodiscard]] std::uint32_t recordsOfClosedStartsDropped() const;

    /**
     * @brief Count the blocks of samples that never came: a node of the path let go of them, or
     *        restarted with them
     * @return The blocks, from any thread
     */
    [[nodiscard]] std::uint32_t blocksMissing() const;

  private:
    /** @brief The starts of a drone remembered as closed */
    static constexpr std::size_t CLOSED_STARTS_KEPT = 4;

    /** @brief A start closed: its records are dropped */
    struct ClosedStart
    {
        std::uint32_t start{0}; ///< The number of the start
        bool logged{false};     ///< The drop was logged
    };

    /** @brief The stream kept for a drone, and its writer */
    struct Drone
    {
        std::uint32_t start{0};                     ///< The start of the stream
        std::unique_ptr<AbsTelemetryWriter> writer; ///< Before the stream, which refers to it
        std::unique_ptr<StartStream> stream;
        std::deque<ClosedStart> closed; ///< The last starts closed, the oldest first
    };

    /** @brief Take a description, in the thread of datalink; always taken */
    datalink::TakeResult onDescription(datalink::NodeId source,
                                       const telemetry_Description &description);

    /** @brief Take a block of samples, in the thread of datalink */
    void onSamples(const datalink::BulkBlock &block);

    /** @brief A drone appeared: nothing, a start comes with its records */
    void onDroneAppeared(datalink::NodeId node);

    /** @brief A drone is lost: its rows held are written, its writer stays open */
    void onDroneLost(datalink::NodeId node);

    /** @brief Get the stream of a start of a drone, the lock held; a stream of another start is
     *         flushed and replaced, and remembered as closed
     *  @return The stream; nullptr for a start closed, whose record is dropped and counted */
    StartStream *streamOf(datalink::NodeId drone, std::uint32_t start);

  private:
    diag::Logger m_logger;
    AbsTelemetryWriterFactory &m_factory;
    mutable std::mutex m_mutex; ///< Guards the drones
    std::map<datalink::NodeId, Drone> m_drones;
    std::uint32_t m_closedDropped{0}; ///< The records dropped for a start closed
    std::uint32_t m_blocksMissing{0}; ///< The blocks of samples that never came
    datalink::ReliableReceiver m_descriptions;
    datalink::NodeWatch m_watch; ///< Last: it calls the methods above
};

} // namespace quadrille::telemetry
