#pragma once

#include "datalink/models/reliable_receive_state.hpp"
#include "datalink/services/node_watch.hpp"
#include "datalink/services/reliable_receiver.hpp"
#include "datalink/types/node_id.hpp"
#include "datalink/types/take_result.hpp"
#include "diag/services/logger.hpp"
#include "telemetry.pb.h"
#include "telemetry/linux/abs_telemetry_writer.hpp"
#include "telemetry/linux/abs_telemetry_writer_factory.hpp"
#include "telemetry/linux/start_stream.hpp"

#include <cstdint>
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
 * @brief Receives the descriptions and the records of samples of the drones, through the reliable
 *        delivery, and writes their rows, one writer per start of each drone
 * @note A record of another start than the one kept for a drone flushes the old stream, which
 *       closes its writer, and makes a new one. A drone lost has its rows held written, and its
 *       writer stays open: heard again with the same start, it goes on in the same writer. Every
 *       record is taken. The callbacks run in the thread of datalink, flush() in the thread of
 *       the program: a mutex guards the streams. Made at start-up, once datalink is started. Not
 *       destroyed while its manager runs: the thread of datalink calls it.
 */
class TelemetryReceiver
{
  public:
    /**
     * @brief Constructor: receives the records, and watches the drones
     * @param datalink Where the records come from; must outlive the receiver
     * @param diag The logs, which gives the logger `telemetry`; must outlive the receiver
     * @param factory Makes the writer of each start; must outlive the receiver
     * @param descriptionStreams The places of the streams of the descriptions, one per drone
     *                           (see ReliableReceiverBuffers); must outlive the receiver
     * @param sampleStreams The same, for the records of samples
     */
    TelemetryReceiver(datalink::DatalinkManager &datalink,
                      diag::DiagManager &diag,
                      AbsTelemetryWriterFactory &factory,
                      std::span<datalink::ReliableReceiveState> descriptionStreams,
                      std::span<datalink::ReliableReceiveState> sampleStreams);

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

  private:
    /** @brief The stream kept for a drone, and its writer */
    struct Drone
    {
        std::uint32_t start{0};                     ///< The start of the stream
        std::unique_ptr<AbsTelemetryWriter> writer; ///< Before the stream, which refers to it
        std::unique_ptr<StartStream> stream;
    };

    /** @brief Take a description, in the thread of datalink; always taken */
    datalink::TakeResult onDescription(datalink::NodeId source,
                                       const telemetry_Description &description);

    /** @brief Take a record of samples, in the thread of datalink; always taken */
    datalink::TakeResult onSamples(datalink::NodeId source, const telemetry_Samples &samples);

    /** @brief A drone appeared: nothing, a start comes with its records */
    void onDroneAppeared(datalink::NodeId node);

    /** @brief A drone is lost: its rows held are written, its writer stays open */
    void onDroneLost(datalink::NodeId node);

    /** @brief Get the stream of a start of a drone, the lock held; a stream of another start is
     *         flushed and replaced */
    StartStream &streamOf(datalink::NodeId drone, std::uint32_t start);

  private:
    diag::Logger m_logger;
    AbsTelemetryWriterFactory &m_factory;
    std::mutex m_mutex; ///< Guards the drones
    std::map<datalink::NodeId, Drone> m_drones;
    datalink::ReliableReceiver m_descriptions;
    datalink::ReliableReceiver m_samples;
    datalink::NodeWatch m_watch; ///< Last: it calls the methods above
};

} // namespace quadrille::telemetry
