#pragma once

#include "datalink/models/transport_counters.hpp"
#include "datalink/services/abs_bulk_link.hpp"
#include "datalink/services/abs_bulk_listener.hpp"
#include "datalink/services/abs_link.hpp"
#include "datalink/services/abs_link_listener.hpp"
#include "datalink/types/neighbour.hpp"

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <span>

namespace quadrille::telemetry
{

/**
 * @brief A link that cuts another one when told: while cut, every frame and every bulk
 *        block sent is dropped, and those received too, as a link out of range
 * @note A frame dropped is answered OK, as a transport that loses it on the way. setCut() is
 *       called from any thread; the rest as AbsLink says.
 */
class CutLink final : public datalink::AbsLink,
                      public datalink::AbsBulkLink,
                      private datalink::AbsLinkListener,
                      private datalink::AbsBulkListener
{
  public:
    /**
     * @brief Constructor
     * @param inner The link it cuts; must outlive it
     * @param innerBulk The same link, for its bulk blocks
     */
    CutLink(datalink::AbsLink &inner, datalink::AbsBulkLink &innerBulk);

  public:
    /**
     * @brief Cut the link, or join it again
     * @param cut True to drop every frame, false to pass them
     */
    void setCut(bool cut);

    /** @brief Start the inner link, its frames received given to the listener unless cut */
    [[nodiscard]] StartResult start(datalink::AbsLinkListener &listener) override;

    /** @copydoc datalink::AbsLink::stop() */
    void stop() override;

    /** @brief Have the inner link give the frames it received; each goes through onFrame() */
    void receivePending() override;

    /** @brief Send a frame through the inner link, or drop it while cut */
    [[nodiscard]] SendResult send(datalink::Neighbour to,
                                  std::span<const std::uint8_t> frame) override;

    /** @brief Broadcast a frame through the inner link, or drop it while cut */
    [[nodiscard]] SendResult broadcast(std::span<const std::uint8_t> frame) override;

    /** @copydoc datalink::AbsLink::flush() */
    [[nodiscard]] std::size_t flush() override;

    /** @copydoc datalink::AbsLink::counters() */
    [[nodiscard]] datalink::TransportCounters counters() const override;

    /** @brief Give the bulk blocks of the inner link to a listener, unless cut */
    void setBulkListener(datalink::AbsBulkListener *listener) override;

    /** @brief Send a bulk block through the inner link, or drop it while cut */
    [[nodiscard]] SendResult sendBulk(datalink::Neighbour to,
                                      std::span<const std::uint8_t> block) override;

    /** @brief Send an acknowledgement of bulk blocks through the inner link, or drop it while cut
     */
    [[nodiscard]] SendResult sendBulkAck(datalink::Neighbour to,
                                         std::span<const std::uint8_t> ack) override;

  private:
    /** @brief Give a frame received to the listener, unless cut; in the context of the inner
     *         link */
    void onFrame(datalink::Neighbour from, std::span<const std::uint8_t> frame) override;

    /** @brief Tell the listener that the inner link has frames to give; in the context of the
     *         inner link */
    void onReceiveDue() override;

    /** @brief Ask the listener for the place of a payload, or none while cut */
    [[nodiscard]] std::span<std::uint8_t> onBulkHeader(
        datalink::Neighbour from, std::span<const std::uint8_t> header) override;

    /** @brief Tell the listener that the payload is in its place */
    void onBulkPayload() override;

    /** @brief Give an acknowledgement of bulk blocks to the listener, unless cut */
    void onBulkAck(datalink::Neighbour from, std::span<const std::uint8_t> ack) override;

  private:
    datalink::AbsLink &m_inner;
    datalink::AbsBulkLink &m_innerBulk;
    /** @brief Set by start(), before the inner link calls onFrame() */
    datalink::AbsLinkListener *m_listener{nullptr};
    /** @brief Set by setBulkListener(), before the inner link gives its bulk blocks */
    std::atomic<datalink::AbsBulkListener *> m_bulkListener{nullptr};
    std::atomic<bool> m_cut{false};
};

} // namespace quadrille::telemetry
