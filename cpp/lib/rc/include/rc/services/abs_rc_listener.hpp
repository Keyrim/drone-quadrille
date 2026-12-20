#pragma once

#include "rc/models/rc_data.hpp"

namespace quadrille::rc
{

/** @brief What a component that takes the data of the radio implements */
class AbsRcListener
{
  public:
    /**
     * @brief The radio has a valid frame, or a new state
     * @note Called from the thread of rc, never from an interrupt: once at each change of the
     *       state, with no commands and no channels, then for each valid frame, including the
     *       one that made the change. It runs in the beat of the frames: it must be short and
     *       never wait.
     * @param data The data; valid only during the call
     */
    virtual void onRcData(const RcData &data) = 0;

  protected:
    /** @brief Not destroyed through this interface */
    ~AbsRcListener() = default;
};

} // namespace quadrille::rc
