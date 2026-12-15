#pragma once

#include "baro/models/baro_measures.hpp"
#include "baro/types/step_result.hpp"

namespace quadrille::baro
{

class AbsBaroBackendListener;

/**
 * @brief The chip of a barometer on its bus: the steps that start it and read it; what is proper
 *        to the chip is behind it
 * @note One step runs at a time: the next one starts once the previous one has ended, or is
 *       aborted. The steps, abort() and measures() are called from one task.
 */
class AbsBaroBackend
{
  public:
    /** @brief Destroyed through this interface by its owner */
    virtual ~AbsBaroBackend() = default;

  public:
    /**
     * @brief Start telling the end of the steps; called once, before the first step
     * @param listener Told, from an interrupt, the end of each step; must outlive the backend
     */
    virtual void start(AbsBaroBackendListener &listener) = 0;

    /**
     * @brief Start the probe: the bus freed if it is held, then the chip checked, there and the
     *        one expected
     * @return OK when the step started, its end told by onStepDone(); else the step failed at
     *         once, and onStepDone() is not called
     */
    [[nodiscard]] virtual StepResult probe() = 0;

    /**
     * @brief Start the configuration: the registers of the chip written
     * @return OK when the step started, its end told by onStepDone(); else the step failed at
     *         once, and onStepDone() is not called
     */
    [[nodiscard]] virtual StepResult configure() = 0;

    /**
     * @brief Start the read of a sample
     * @return OK when the step started, its end told by onStepDone(); else the step failed at
     *         once, and onStepDone() is not called
     */
    [[nodiscard]] virtual StepResult read() = 0;

    /**
     * @brief Abort the step that runs; nothing when none runs
     * @note Once it returns, onStepDone() is not called for the step aborted.
     */
    virtual void abort() = 0;

    /**
     * @brief Get the values of the last read that ended OK
     * @return The measures; each empty when the chip did not give it
     */
    [[nodiscard]] virtual BaroMeasures measures() const = 0;
};

} // namespace quadrille::baro
