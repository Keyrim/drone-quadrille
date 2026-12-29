#include "telemetry/services/datalink_telemetry_uplink.hpp"

#include "datalink/models/reliable_sender_storage.hpp"
#include "datalink/services/bulk_lane.hpp"
#include "datalink/services/reliable_sender_base.hpp"
#include "datalink/types/node_type.hpp"
#include "telemetry.pb.h"
#include "telemetry/services/abs_telemetry_uplink.hpp"

#include <cstddef>
#include <cstdint>
#include <span>

namespace quadrille::telemetry
{

DatalinkTelemetryUplink::DatalinkTelemetryUplink(datalink::DatalinkManager &datalink,
                                                 datalink::BulkLane &samples,
                                                 datalink::ReliableSenderStorage descriptions)
    : m_samples(samples),
      m_descriptions(datalink, datalink::NodeType::BACKEND, descriptions)
{
}

std::span<std::uint8_t> DatalinkTelemetryUplink::openBlock()
{
    return m_samples.open();
}

void DatalinkTelemetryUplink::sealBlock(std::size_t size)
{
    m_samples.seal(size);
}

bool DatalinkTelemetryUplink::isBehind() const
{
    return m_samples.held() > m_samples.capacity() / 2;
}

AbsTelemetryUplink::SendResult DatalinkTelemetryUplink::sendDescription(
    const telemetry_Description &record)
{
    return Result(m_descriptions.send(record));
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
