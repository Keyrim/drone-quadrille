#pragma once

namespace quadrille::imu
{

/** @brief What the driver of imu calls in its task, once woken up */
class AbsImuDriverListener
{
  public:
    /**
     * @brief Called by the driver, in its task, after one or more wake-ups
     * @note Never twice at once.
     */
    virtual void onWakeUp() = 0;

  protected:
    /** @brief Not destroyed through this interface */
    ~AbsImuDriverListener() = default;
};

} // namespace quadrille::imu
