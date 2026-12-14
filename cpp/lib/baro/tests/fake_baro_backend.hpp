#pragma once

#include "baro/models/baro_measures.hpp"
#include "baro/services/abs_baro_backend.hpp"
#include "baro/services/abs_baro_backend_listener.hpp"
#include "baro/types/step_result.hpp"

#include <cstddef>

namespace quadrille::baro
{

/**
 * @brief A backend of a barometer for the tests: counts each call, and lets the test play the
 *        chip through the listener, in the thread of the test
 * @note configure() ends at once, as the real one: the test never finishes it.
 */
class FakeBaroBackend : public AbsBaroBackend
{
  public:
    void start(AbsBaroBackendListener &listener) override
    {
        ++starts;
        m_listener = &listener;
    }

    [[nodiscard]] StepResult probe() override
    {
        ++probes;
        return immediate;
    }

    [[nodiscard]] StepResult configure() override
    {
        ++configures;
        return configureResult;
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

    [[nodiscard]] BaroMeasures measures() const override
    {
        return measuresValue;
    }

    /** @brief End the step that runs, as its interrupt would */
    void finish(StepResult result)
    {
        m_listener->onStepDone(result);
    }

    StepResult immediate{StepResult::OK};       ///< What a probe or a read returns when started
    StepResult configureResult{StepResult::OK}; ///< What configure() returns
    bool finishDuringAbort{false}; ///< Whether abort() ends the step OK before it returns
    BaroMeasures measuresValue;    ///< What measures() returns
    std::size_t starts{0};         ///< How many times start() was called
    std::size_t probes{0};         ///< How many times probe() was called
    std::size_t configures{0};     ///< How many times configure() was called
    std::size_t reads{0};          ///< How many times read() was called
    std::size_t aborts{0};         ///< How many times abort() was called

  private:
    AbsBaroBackendListener *m_listener{nullptr};
};

} // namespace quadrille::baro
