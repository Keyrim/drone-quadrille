#pragma once

#include "datalink/models/reliable_sender_storage.hpp"
#include "datalink/services/bulk_lane.hpp"
#include "datalink/services/one_of_type_sender.hpp"
#include "telemetry.pb.h"
#include "telemetry/services/abs_telemetry_uplink.hpp"

#include <cstddef>
#include <cstdint>
#include <span>

namespace quadrille::datalink
{
class DatalinkManager;
} // namespace quadrille::datalink

namespace quadrille::telemetry
{

/**
 * @brief The uplink of telemetry over datalink, to the first backend heard: the blocks of samples
 * by the bulk lane, the descriptions by the reliable delivery
 * @note The samples and the descriptions share no place: the samples never keep a description from
 *       going. Made at start-up once datalink is
 *       started, a member of its owner; never destroyed while its manager is started.
 */
class DatalinkTelemetryUplink final : public AbsTelemetryUplink
{
  public:
    /**
     * @brief Constructor
     * @param datalink Where the records are sent; must outlive the uplink
     * @param samples The bulk lane of the drone, which telemetry alone fills; must outlive the
     * uplink
     * @param descriptions One stream and the places of the descriptions held until the backend
     *                     acknowledges them (ReliableSenderBuffers<1, SLOTS>); must outlive the
     *                     uplink
     */
    DatalinkTelemetryUplink(datalink::DatalinkManager &datalink,
                            datalink::BulkLane &samples,
                            datalink::ReliableSenderStorage descriptions);

  public:
    /** @copydoc AbsTelemetryUplink::openBlock() */
    [[nodiscard]] std::span<std::uint8_t> openBlock() override;

    /** @copydoc AbsTelemetryUplink::sealBlock() */
    void sealBlock(std::size_t size) override;

    /** @copydoc AbsTelemetryUplink::isBehind() */
    [[nodiscard]] bool isBehind() const override;

    /** @copydoc AbsTelemetryUplink::sendDescription() */
    [[nodiscard]] SendResult sendDescription(const telemetry_Description &record) override;

  private:
    /** @brief Turn the answer of a sender into the answer of the uplink */
    [[nodiscard]] static SendResult Result(datalink::ReliableSendResult result);

  private:
    datalink::BulkLane &m_samples;
    datalink::OneOfTypeSender<telemetry_Description> m_descriptions;
};

} // namespace quadrille::telemetry
