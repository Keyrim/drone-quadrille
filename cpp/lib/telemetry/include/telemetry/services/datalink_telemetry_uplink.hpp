#pragma once

#include "datalink/models/reliable_counters.hpp"
#include "datalink/models/reliable_sender_storage.hpp"
#include "datalink/services/one_of_type_sender.hpp"
#include "telemetry.pb.h"
#include "telemetry/services/abs_telemetry_uplink.hpp"

namespace quadrille::datalink
{
class DatalinkManager;
} // namespace quadrille::datalink

namespace quadrille::telemetry
{

/**
 * @brief The uplink of telemetry over the reliable delivery of datalink: the records go to the
 *        first backend heard, and are kept until it acknowledges them
 * @note Two OneOfTypeSender, one per message, over the slots the program gives: a record of
 *       samples never takes the place of a description. Made at start-up once datalink is
 *       started, a member of its owner; never destroyed while its manager is started.
 */
class DatalinkTelemetryUplink final : public AbsTelemetryUplink
{
  public:
    /**
     * @brief Constructor
     * @param datalink Where the records are sent; must outlive the uplink
     * @param samples One stream and the places of the records of samples held until the backend
     *                acknowledges them (ReliableSenderBuffers<1, SLOTS>); must outlive the uplink
     * @param descriptions The same, for the descriptions; must outlive the uplink
     */
    DatalinkTelemetryUplink(datalink::DatalinkManager &datalink,
                            datalink::ReliableSenderStorage samples,
                            datalink::ReliableSenderStorage descriptions);

  public:
    /** @copydoc AbsTelemetryUplink::sendSamples() */
    [[nodiscard]] SendResult sendSamples(const telemetry_Samples &record) override;

    /** @copydoc AbsTelemetryUplink::sendDescription() */
    [[nodiscard]] SendResult sendDescription(const telemetry_Description &record) override;

    /**
     * @brief Get what the sender of the samples refused or dropped
     * @return The counters, from any thread
     */
    [[nodiscard]] datalink::ReliableCounters samplesCounters() const;

  private:
    /** @brief Turn the answer of a sender into the answer of the uplink */
    [[nodiscard]] static SendResult Result(datalink::ReliableSendResult result);

  private:
    datalink::OneOfTypeSender<telemetry_Samples> m_samples;
    datalink::OneOfTypeSender<telemetry_Description> m_descriptions;
};

} // namespace quadrille::telemetry
