#include "telemetry/linux/telemetry_receiver.hpp"

#include "datalink/models/reliable_receive_state.hpp"
#include "datalink/services/datalink_manager.hpp"
#include "datalink/types/node_id.hpp"
#include "datalink/types/node_type.hpp"
#include "datalink/types/take_result.hpp"
#include "diag/services/diag_manager.hpp"
#include "telemetry.pb.h"
#include "telemetry/linux/abs_telemetry_writer_factory.hpp"
#include "telemetry/linux/start_stream.hpp"

#include <algorithm>
#include <cstdint>
#include <memory>
#include <mutex>
#include <span>
#include <utility>

namespace quadrille::telemetry
{

TelemetryReceiver::TelemetryReceiver(datalink::DatalinkManager &datalink,
                                     diag::DiagManager &diag,
                                     AbsTelemetryWriterFactory &factory,
                                     std::span<datalink::ReliableReceiveState> descriptionStreams,
                                     std::span<datalink::ReliableReceiveState> sampleStreams)
    : m_logger(diag.createLogger("telemetry")),
      m_factory(factory),
      m_descriptions(
          datalink.receiveReliable<telemetry_Description, &TelemetryReceiver::onDescription>(
              *this, descriptionStreams)),
      m_samples(datalink.receiveReliable<telemetry_Samples, &TelemetryReceiver::onSamples>(
          *this, sampleStreams)),
      m_watch(
          datalink.watchNodes<&TelemetryReceiver::onDroneAppeared, &TelemetryReceiver::onDroneLost>(
              *this, datalink::NodeType::FLIGHT_CONTROLLER))
{
}

TelemetryReceiver::~TelemetryReceiver()
{
    flush();
}

void TelemetryReceiver::flush()
{
    const std::scoped_lock guard{m_mutex};
    for (auto &[node, drone] : m_drones)
    {
        drone.stream->flush();
    }
}

std::uint32_t TelemetryReceiver::recordsOfClosedStartsDropped() const
{
    const std::scoped_lock guard{m_mutex};
    return m_closedDropped;
}

datalink::TakeResult TelemetryReceiver::onDescription(datalink::NodeId source,
                                                      const telemetry_Description &description)
{
    const std::scoped_lock guard{m_mutex};
    if (StartStream *stream = streamOf(source, description.start); stream != nullptr)
    {
        stream->takeDescription(description);
    }
    return datalink::TakeResult::OK;
}

datalink::TakeResult TelemetryReceiver::onSamples(datalink::NodeId source,
                                                  const telemetry_Samples &samples)
{
    const std::scoped_lock guard{m_mutex};
    if (StartStream *stream = streamOf(source, samples.start); stream != nullptr)
    {
        stream->takeSamples(samples);
    }
    return datalink::TakeResult::OK;
}

void TelemetryReceiver::onDroneAppeared(datalink::NodeId /*node*/)
{
    // Nothing: a start comes with its descriptions and its records
}

void TelemetryReceiver::onDroneLost(datalink::NodeId node)
{
    const std::scoped_lock guard{m_mutex};
    const auto drone = m_drones.find(node);
    if (drone != m_drones.end())
    {
        drone->second.stream->writeHeld();
    }
}

StartStream *TelemetryReceiver::streamOf(datalink::NodeId drone, std::uint32_t start)
{
    Drone &kept = m_drones[drone];
    const auto closed = std::ranges::find(kept.closed, start, &ClosedStart::start);
    if (closed != kept.closed.end())
    {
        ++m_closedDropped;
        if (!closed->logged)
        {
            closed->logged = true;
            m_logger.warning() << "node " << drone << ": record of closed start " << start
                               << " dropped";
        }
        return nullptr;
    }
    if (kept.stream == nullptr || kept.start != start)
    {
        if (kept.stream != nullptr)
        {
            m_logger.info() << "node " << drone << " started again: start " << kept.start
                            << " closed, start " << start << " opens";
            kept.stream->flush();
            kept.closed.push_back(ClosedStart{.start = kept.start});
            if (kept.closed.size() > CLOSED_STARTS_KEPT)
            {
                kept.closed.pop_front();
            }
        }
        // The stream refers to its writer: the old stream goes before the old writer
        kept.stream.reset();
        kept.writer = m_factory.make();
        kept.stream = std::make_unique<StartStream>(m_logger, *kept.writer, drone, start);
        kept.start = start;
    }
    return kept.stream.get();
}

} // namespace quadrille::telemetry
