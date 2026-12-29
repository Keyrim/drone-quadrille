#pragma once

#include "datalink/types/neighbour.hpp"

#include <cstdint>
#include <span>

namespace quadrille::datalink
{

/**
 * @brief What a link gives the bulk blocks it receives to
 * @note Every method is called by the link in its own context, one call at a time per link: its
 *       thread, or the thread of the listener in AbsLink::receivePending(). Each returns at once.
 */
class AbsBulkListener
{
  public:
    /**
     * @brief The header of a bulk block came: gives the place of its payload, which the link writes
     *        there itself, so that it is copied once
     * @param from The neighbour that sent it
     * @param header The BULK_HEADER_SIZE bytes of the header, valid only during the call
     * @return The place, of the size the header gives, until onBulkPayload() or the next header of
     *         the link; empty when the block is not taken: the link skips its payload
     */
    [[nodiscard]] virtual std::span<std::uint8_t> onBulkHeader(
        Neighbour from, std::span<const std::uint8_t> header) = 0;

    /** @brief The payload is whole in the place the last onBulkHeader() gave */
    virtual void onBulkPayload() = 0;

    /**
     * @brief An acknowledgement of bulk blocks came
     * @param from The neighbour that sent it
     * @param ack Its bytes, valid only during the call
     */
    virtual void onBulkAck(Neighbour from, std::span<const std::uint8_t> ack) = 0;

  protected:
    /** @brief Not destroyed through this interface */
    ~AbsBulkListener() = default;
};

} // namespace quadrille::datalink
