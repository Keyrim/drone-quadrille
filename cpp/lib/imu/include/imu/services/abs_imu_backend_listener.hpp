#pragma once

#include "imu/types/step_result.hpp"

namespace quadrille::imu
{

/** @brief What the backend of an IMU tells, from an interrupt */
class AbsImuBackendListener
{
  public:
    /**
     * @brief The IMU has a sample ready
     * @note Called from an interrupt, from the start of the backend on, whatever runs.
     */
    virtual void onDataReady() = 0;

    /**
     * @brief The step that started has ended
     * @note Called from an interrupt, once per step that started, unless the step is aborted
     *       first.
     * @param result How it ended
     */
    virtual void onStepDone(StepResult result) = 0;

  protected:
    /** @brief Not destroyed through this interface */
    ~AbsImuBackendListener() = default;
};

} // namespace quadrille::imu
