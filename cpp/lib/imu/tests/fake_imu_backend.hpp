#pragma once

#include "imu/models/imu_measures.hpp"
#include "imu/models/vector3.hpp"
#include "imu/services/abs_imu_backend.hpp"
#include "imu/services/abs_imu_backend_listener.hpp"
#include "imu/types/step_result.hpp"

#include <cstddef>
#include <optional>

namespace quadrille::imu
{

/**
 * @brief A backend of an IMU for the tests: counts each call, and lets the test play the chips
 *        through the listener, in the thread of the test
 */
class FakeImuBackend : public AbsImuBackend
{
  public:
    [[nodiscard]] StartResult start(AbsImuBackendListener &listener) override
    {
        ++starts;
        m_listener = &listener;
        return startResult;
    }

    [[nodiscard]] StepResult probe() override
    {
        ++probes;
        return immediate;
    }

    [[nodiscard]] StepResult configure() override
    {
        ++configures;
        return immediate;
    }

    [[nodiscard]] StepResult read() override
    {
        ++reads;
        return immediate;
    }

    void abort() override
    {
        ++aborts;
        if (finishDuringAbort)
        {
            m_listener->onStepDone(StepResult::OK);
        }
    }

    [[nodiscard]] ImuMeasures measures() const override
    {
        return measuresValue;
    }

    [[nodiscard]] bool isCompassTurn() const override
    {
        return compassTurnValue;
    }

    [[nodiscard]] std::optional<Vector3> magneticField() const override
    {
        return fieldValue;
    }

    [[nodiscard]] StepResult compassResult() const override
    {
        return compassValue;
    }

    /** @brief End the step that runs, as its interrupt would */
    void finish(StepResult result)
    {
        m_listener->onStepDone(result);
    }

    /** @brief Tell a data ready, as its interrupt would */
    void fireDataReady()
    {
        m_listener->onDataReady();
    }

    StartResult startResult{StartResult::OK}; ///< What start() returns
    StepResult immediate{StepResult::OK};     ///< What each step returns when it is started
    bool finishDuringAbort{false};           ///< Whether abort() ends the step OK before it returns
    ImuMeasures measuresValue;               ///< What measures() returns
    bool compassTurnValue{false};            ///< What isCompassTurn() returns
    std::optional<Vector3> fieldValue;       ///< What magneticField() returns
    StepResult compassValue{StepResult::OK}; ///< What compassResult() returns
    std::size_t starts{0};                   ///< How many times start() was called
    std::size_t probes{0};                   ///< How many times probe() was called
    std::size_t configures{0};               ///< How many times configure() was called
    std::size_t reads{0};                    ///< How many times read() was called
    std::size_t aborts{0};                   ///< How many times abort() was called

  private:
    AbsImuBackendListener *m_listener{nullptr};
};

} // namespace quadrille::imu
