#pragma once

#include "datalink/types/neighbour.hpp"

#include <cstdint>
#include <span>

namespace quadrille::datalink
{

/** @brief What a link gives the frames it receives to */
class AbsLinkListener
{
  public:
    /**
     * @brief Called by the link for each frame received, in the context of the link: its own
     *        thread, or the thread of the listener in AbsLink::receivePending()
     * @note Copies the frame and returns at once: the link may call it from a thread of its own.
     * @param from The neighbour that sent the frame, to send back to it
     * @param frame The bytes received; any bytes, valid only during the call
     */
    virtual void onFrame(Neighbour from, std::span<const std::uint8_t> frame) = 0;

    /**
     * @brief Called by a link that has no thread of its own when bytes came: asks for a call of
     *        AbsLink::receivePending() in the thread of the listener
     * @note From a thread, or from an interrupt whose priority allows calls to the OS; never
     *       waits. Several before the call of receivePending() make one call.
     */
    virtual void onReceiveDue() = 0;

  protected:
    /** @brief Not destroyed through this interface */
    ~AbsLinkListener() = default;
};

} // namespace quadrille::datalink
