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
     * @brief Called by the link for each frame received, in the context of the link
     * @note Copies the frame and returns at once: the link may call it from a thread of its own.
     * @param from The neighbour that sent the frame, to send back to it
     * @param frame The bytes received; any bytes, valid only during the call
     */
    virtual void onFrame(Neighbour from, std::span<const std::uint8_t> frame) = 0;

  protected:
    /** @brief Not destroyed through this interface */
    ~AbsLinkListener() = default;
};

} // namespace quadrille::datalink
