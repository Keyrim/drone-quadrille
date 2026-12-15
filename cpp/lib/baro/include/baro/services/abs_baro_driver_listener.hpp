#pragma once

namespace quadrille::baro
{

/** @brief What the driver of baro calls in its task, once woken up */
class AbsBaroDriverListener
{
  public:
    /**
     * @brief Called by the driver, in its task, after one or more wake-ups
     * @note Never twice at once.
     */
    virtual void onWakeUp() = 0;

  protected:
    /** @brief Not destroyed through this interface */
    ~AbsBaroDriverListener() = default;
};

} // namespace quadrille::baro
