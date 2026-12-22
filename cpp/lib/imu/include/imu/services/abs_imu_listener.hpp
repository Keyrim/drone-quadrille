#pragma once

#include "imu/models/compass_data.hpp"
#include "imu/models/imu_data.hpp"

namespace quadrille::imu
{

/** @brief What a component that takes the data of the IMU implements */
class AbsImuListener
{
  public:
    /**
     * @brief The IMU has a sample, or a new state
     * @note Called from the thread of the object of imu, never from an interrupt: a sample at each
     *       read while MEASURING, a failed read included, except the read that loses the IMU and a
     *       read aborted by the watchdog, which give none; and once at each change of the state.
     *       It runs in the beat of the samples: it must be short and never wait.
     * @param data The data; valid only during the call
     */
    virtual void onImuData(const ImuData &data) = 0;

    /**
     * @brief The compass had its turn: a new field, or none when it failed or overflowed
     * @note Called from the thread of the object of imu, just after onImuData() for the sample of
     *       the same step, with its time: at each turn of the compass while MEASURING, whether it
     *       answered or not. Not called when the IMU is not MEASURING, which onImuData() tells,
     *       nor for a turn whose step failed or was aborted. It must be short and never wait.
     * @param data The data; valid only during the call
     */
    virtual void onCompassData(const CompassData &data) = 0;

  protected:
    /** @brief Not destroyed through this interface */
    ~AbsImuListener() = default;
};

} // namespace quadrille::imu
