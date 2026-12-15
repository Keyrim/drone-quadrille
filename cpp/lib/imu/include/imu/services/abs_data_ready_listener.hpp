#pragma once

namespace quadrille::imu
{

/** @brief What a data ready pin calls when the IMU has a sample ready */
class AbsDataReadyListener
{
  public:
    /**
     * @brief The IMU has a sample ready
     * @note Called from an interrupt.
     */
    virtual void onDataReady() = 0;

  protected:
    /** @brief Not destroyed through this interface */
    ~AbsDataReadyListener() = default;
};

} // namespace quadrille::imu
