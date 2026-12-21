#pragma once

#include "datalink/models/transport_counters.hpp"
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
 * @brief A link that cuts another one when told: while cut, every block sent is dropped, and every
 *        block received too, as a link out of range
 * @note A block dropped is answered OK, as a transport that loses it on the way. setCut() is
 *       called from any thread; the rest as AbsLink says.
 */
class CutLink final : public datalink::AbsLink, private datalink::AbsLinkListener
{
  public:
    /**
     * @brief Constructor
     * @param inner The link it cuts; must outlive it
     */
    explicit CutLink(datalink::AbsLink &inner);

  public:
    /**
     * @brief Cut the link, or join it again
     * @param cut True to drop every block, false to pass them
     */
    void setCut(bool cut);

    /** @brief Start the inner link, its blocks received given to the listener unless cut */
    [[nodiscard]] StartResult start(datalink::AbsLinkListener &listener) override;

    /** @copydoc datalink::AbsLink::stop() */
    void stop() override;

    /** @brief Have the inner link give the blocks it received; each goes through onFrame() */
    void receivePending() override;

    /** @brief Send a block through the inner link, or drop it while cut */
    [[nodiscard]] SendResult send(datalink::Neighbour to,
                                  std::span<const std::uint8_t> block) override;

    /** @brief Broadcast a block through the inner link, or drop it while cut */
    [[nodiscard]] SendResult broadcast(std::span<const std::uint8_t> block) override;

    /** @copydoc datalink::AbsLink::flush() */
    [[nodiscard]] std::size_t flush() override;

    /** @copydoc datalink::AbsLink::counters() */
    [[nodiscard]] datalink::TransportCounters counters() const override;

  private:
    /** @brief Give a block received to the listener, unless cut; in the context of the inner
     *         link */
    void onFrame(datalink::Neighbour from, std::span<const std::uint8_t> frame) override;

    /** @brief Tell the listener that the inner link has blocks to give; in the context of the
     *         inner link */
    void onReceiveDue() override;

  private:
    datalink::AbsLink &m_inner;
    /** @brief Set by start(), before the inner link calls onFrame() */
    datalink::AbsLinkListener *m_listener{nullptr};
    std::atomic<bool> m_cut{false};
};

} // namespace quadrille::telemetry
