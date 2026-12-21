#include "telemetry/services/datalink_telemetry_uplink.hpp"

#include "datalink/models/reliable_counters.hpp"
#include "datalink/models/reliable_sender_storage.hpp"
#include "datalink/services/reliable_sender_base.hpp"
#include "datalink/types/node_type.hpp"
#include "telemetry.pb.h"
#include "telemetry/services/abs_telemetry_uplink.hpp"

namespace quadrille::telemetry
{

DatalinkTelemetryUplink::DatalinkTelemetryUplink(datalink::DatalinkManager &datalink,
                                                 datalink::ReliableSenderStorage samples,
                                                 datalink::ReliableSenderStorage descriptions)
    : m_samples(datalink, datalink::NodeType::BACKEND, samples),
      m_descriptions(datalink, datalink::NodeType::BACKEND, descriptions)
{
}

AbsTelemetryUplink::SendResult DatalinkTelemetryUplink::sendSamples(const telemetry_Samples &record)
{
    return Result(m_samples.send(record));
}

AbsTelemetryUplink::SendResult DatalinkTelemetryUplink::sendDescription(
    const telemetry_Description &record)
{
    return Result(m_descriptions.send(record));
}

datalink::ReliableCounters DatalinkTelemetryUplink::samplesCounters() const
{
    return m_samples.counters();
}

AbsTelemetryUplink::SendResult DatalinkTelemetryUplink::Result(datalink::ReliableSendResult result)
{
    switch (result)
    {
        case datalink::ReliableSendResult::OK:
            return SendResult::OK;
        case datalink::ReliableSendResult::FULL:
            return SendResult::FULL;
        default:
            return SendResult::FAILED;
    }
}

} // namespace quadrille::telemetry
