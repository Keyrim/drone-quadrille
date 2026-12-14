#pragma once

#include "baro/types/step_result.hpp"

namespace quadrille::baro
{

/** @brief What the backend of a barometer tells, from an interrupt */
class AbsBaroBackendListener
{
  public:
    /**
     * @brief The step that started has ended
     * @note Called from an interrupt, once per step that started, unless the step is aborted
     *       first.
     * @param result How it ended
     */
    virtual void onStepDone(StepResult result) = 0;

  protected:
    /** @brief Not destroyed through this interface */
    ~AbsBaroBackendListener() = default;
};

} // namespace quadrille::baro
