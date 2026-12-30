#pragma once

#include "rc/models/rc_sticks_data.hpp"
#include "rc/models/rc_switches_data.hpp"

namespace quadrille::rc
{

/**
 * @brief What a component that takes the data of the radio implements
 * @note Called from the thread of rc, never from an interrupt. For each valid frame, onRcSticks()
 *       then onRcSwitches(), with the same time, even when nothing moved since the frame before. At
 *       each change of the state of the link, onRcSwitches() alone, with no switches, before the
 *       two calls of the frame that made the change, if one did. They run in the beat of the
 *       frames: they must be short and never wait.
 */
class AbsRcListener
{
  public:
    /**
     * @brief The radio has a valid frame: its sticks
     * @param data The sticks; valid only during the call
     */
    virtual void onRcSticks(const RcSticksData &data) = 0;

    /**
     * @brief The radio has a valid frame, whose sticks were just told: its switches; or the link
     *        has a new state
     * @param data The switches, or the new state with none; valid only during the call
     */
    virtual void onRcSwitches(const RcSwitchesData &data) = 0;

  protected:
    /** @brief Not destroyed through this interface */
    ~AbsRcListener() = default;
};

} // namespace quadrille::rc
