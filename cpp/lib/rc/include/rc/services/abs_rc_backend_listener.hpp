#pragma once

#include "rc/models/rc_channels.hpp"

namespace quadrille::rc
{

/** @brief What a backend of the radio calls when bytes came, for each frame it decoded, and when
 *         its frames come from another radio */
class AbsRcBackendListener
{
  public:
    /**
     * @brief Something to take: called from an interrupt, or from a thread, the one of the timers
     *        for instance
     * @note It only tells, and never waits; the frames come with AbsRcBackend::take().
     */
    virtual void onReceivedFromInterrupt() = 0;

    /**
     * @brief A frame with a right checksum
     * @note Called in the thread of rc, from AbsRcBackend::take(), once for each valid frame.
     * @param channels The channels of the frame; valid only during the call
     */
    virtual void onFrame(const RcChannels &channels) = 0;

    /**
     * @brief A frame with a wrong checksum
     * @note Called in the thread of rc, from AbsRcBackend::take(), once for each frame dropped.
     */
    virtual void onFrameDropped() = 0;

    /**
     * @brief The frames to come are of another radio than those before, or of the same one taken
     *        again: what those told, a switch that is off for instance, says nothing of it
     * @note Called in the thread of rc, from AbsRcBackend::take(), before any frame of that radio.
     *       A backend that reads one radio, always the same, never calls it.
     */
    virtual void onSourceChanged() = 0;

  protected:
    /** @brief Not destroyed through this interface */
    ~AbsRcBackendListener() = default;
};

} // namespace quadrille::rc
