#pragma once

namespace quadrille::datalink
{

/** @brief What the driver of datalink calls in its thread, once woken up */
class AbsDatalinkDriverListener
{
  public:
    /**
     * @brief Called by the driver, in its thread, after one or more calls of wakeUp()
     * @note Called without the lock of the driver held, and never twice at once.
     */
    virtual void onWakeUp() = 0;

  protected:
    /** @brief Not destroyed through this interface */
    ~AbsDatalinkDriverListener() = default;
};

} // namespace quadrille::datalink
