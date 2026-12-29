#pragma once

#include "datalink/services/abs_link.hpp"
#include "datalink/types/neighbour.hpp"

#include <cstdint>
#include <span>

namespace quadrille::datalink
{

class AbsBulkListener;

/**
 * @brief The side of a transport that carries bulk blocks, beside the blocks of AbsLink: up to
 *        BULK_BLOCK_SIZE bytes each, one datagram or one run of the line
 * @note The transport drops a header that is damaged. The payload of a block may come damaged on a
 *       stream: the CRC of its header tells.
 */
class AbsBulkLink
{
  public:
    /**
     * @brief Give the bulk blocks received to a listener from now on
     * @param listener The listener, or nullptr for none: the blocks received are then skipped; it
     *                 must outlive the link started
     */
    virtual void setBulkListener(AbsBulkListener *listener) = 0;

    /**
     * @brief Send a bulk block to a neighbour; never waits, and logs nothing
     * @note In the thread that calls AbsLink::send().
     * @param to The neighbour
     * @param block The header, then the payload. A link may read the payload where it is until it
     *              is on the line: written meanwhile, it is sent damaged, which its CRC tells.
     * @return OK when the block is handed to the transport; FAILED when it has no room now
     */
    [[nodiscard]] virtual AbsLink::SendResult sendBulk(Neighbour to,
                                                       std::span<const std::uint8_t> block) = 0;

    /**
     * @brief Send an acknowledgement of bulk blocks to a neighbour; never waits, and logs nothing
     * @note In the thread that calls AbsLink::send().
     * @param to The neighbour
     * @param ack Its bytes, copied
     * @return OK when it is handed to the transport, else FAILED
     */
    [[nodiscard]] virtual AbsLink::SendResult sendBulkAck(Neighbour to,
                                                          std::span<const std::uint8_t> ack) = 0;

  protected:
    /** @brief Not destroyed through this interface */
    ~AbsBulkLink() = default;
};

} // namespace quadrille::datalink
