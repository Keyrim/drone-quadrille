#pragma once

#include "datalink/types/delivery.hpp"
#include "datalink/types/neighbour.hpp"
#include "time/types/clocks.hpp"

#include <cstdint>
#include <span>

namespace quadrille::datalink
{

/**
 * @brief What a link layer tells the layer above: the envelopes received, and its neighbours
 *        that come and go
 * @note Called from the call of the link layer that found it, onBlock() or process(), in the
 *       thread that called it.
 */
class AbsLinkLayerListener
{
  public:
    /**
     * @brief An envelope came from a neighbour up, once
     * @param link The index of the link layer
     * @param from The neighbour it came from
     * @param delivery How it came: ACKED for a DATA, NO_ACK for a DATA_NO_ACK
     * @param envelope The bytes of the envelope, not decoded; valid only during the call
     * @param now The time it was given to the link layer
     */
    virtual void onEnvelope(std::uint8_t link,
                            Neighbour from,
                            Delivery delivery,
                            std::span<const std::uint8_t> envelope,
                            time::TimePoint<time::SystemClock> now) = 0;

    /**
     * @brief A neighbour is up: greeted, or started again
     * @param link The index of the link layer
     * @param neighbour The neighbour
     * @param now The time it came up
     */
    virtual void onNeighbourUp(std::uint8_t link,
                               Neighbour neighbour,
                               time::TimePoint<time::SystemClock> now) = 0;

    /**
     * @brief A neighbour up is down: lost, refused a frame, or started again
     * @note A neighbour started again is told down, then up.
     * @param link The index of the link layer
     * @param neighbour The neighbour
     */
    virtual void onNeighbourDown(std::uint8_t link, Neighbour neighbour) = 0;

    /**
     * @brief A neighbour greeted with another version of the protocol; told once until it greets
     *        with the same version, or its place is taken
     * @param link The index of the link layer
     * @param neighbour The neighbour
     * @param version The version it greeted with
     */
    virtual void onIncompatible(std::uint8_t link, Neighbour neighbour, std::uint8_t version) = 0;

  protected:
    /** @brief Not destroyed through this interface */
    ~AbsLinkLayerListener() = default;
};

} // namespace quadrille::datalink
