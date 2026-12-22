#pragma once

#include "attitude/models/attitude_data.hpp"

namespace quadrille::attitude
{

/** @brief What a component that takes the attitude of the drone implements */
class AbsAttitudeListener
{
  public:
    /**
     * @brief The attitude has a new value, or a new state
     * @note Called from the thread that calls AttitudeEstimator, that of the object of imu: while
     *       READY, at each sample of the IMU that has its values; and once at each change of the
     *       state, that to READY with its first orientation. A change of the heading is told by the
     *       call of the next sample. It runs in the beat of the samples: it must be short and never
     *       wait.
     * @param data The data; valid only during the call
     */
    virtual void onAttitude(const AttitudeData &data) = 0;

  protected:
    /** @brief Not destroyed through this interface */
    ~AbsAttitudeListener() = default;
};

} // namespace quadrille::attitude
