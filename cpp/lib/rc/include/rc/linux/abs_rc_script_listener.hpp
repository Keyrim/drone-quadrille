#pragma once

#include <cstddef>

namespace quadrille::rc
{

/** @brief What is told where a script played in the place of a radio is */
class AbsRcScriptListener
{
  public:
    /**
     * @brief A step starts: the next frame given to rc is of it, or of a later one told just after
     * @note Called in the thread of rc, from AbsRcBackend::take(), before that frame: it must be
     *       short and never wait. A step shorter than the time between two frames may have none: it
     *       is told all the same.
     * @param step Its place in the script, from 0; each is told once, in order
     */
    virtual void onStepStarted(std::size_t step) = 0;

    /**
     * @brief The last step is over; its last channels go on
     * @note Called in the same way, once, after each onStepStarted().
     */
    virtual void onScriptOver() = 0;

  protected:
    /** @brief Not destroyed through this interface */
    ~AbsRcScriptListener() = default;
};

} // namespace quadrille::rc
