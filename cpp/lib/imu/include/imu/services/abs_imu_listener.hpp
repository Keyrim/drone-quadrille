#pragma once

#include "imu/models/imu_data.hpp"

namespace quadrille::imu
{

/** @brief What a component that takes the data of the IMU implements */
class AbsImuListener
{
  public:
    /**
     * @brief The IMU has a sample, or a new state
     * @note Called from the task of imu, never from an interrupt: at each sample while MEASURING,
     *       a failed read included, and once at each change of the state. It runs in the beat of
     *       the samples: it must be short and never wait.
     * @param data The data; valid only during the call
     */
    virtual void onImuData(const ImuData &data) = 0;

  protected:
    /** @brief Not destroyed through this interface */
    ~AbsImuListener() = default;
};

} // namespace quadrille::imu
