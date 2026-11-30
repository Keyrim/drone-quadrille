#pragma once

namespace quadrille::time
{

/** @brief What a clock driver wakes up when the deadline it was given is reached */
class AbsWakeUpListener
{
  public:
    /**
     * @brief Called by the clock driver, in its own context, once the deadline is reached
     * @note Called without the lock of the driver held.
     */
    virtual void onWakeUp() = 0;

  protected:
    /** @brief Not destroyed through this interface */
    ~AbsWakeUpListener() = default;
};

} // namespace quadrille::time
