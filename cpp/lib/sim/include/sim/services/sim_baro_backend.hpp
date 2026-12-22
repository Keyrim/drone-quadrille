#pragma once

#include "baro/models/baro_measures.hpp"
#include "baro/services/abs_baro_backend.hpp"
#include "baro/types/step_result.hpp"

#include <optional>

namespace quadrille::baro
{
class AbsBaroBackendListener;
} // namespace quadrille::baro

namespace quadrille::sim
{

/**
 * @brief The barometer of a simulated drone: what Gazebo measured, given by SimManager
 * @note Each step ends OK, within its own call, but a read before the first pressure, which has
 *       nothing to give: a simulated chip never fails. Everything is called from the thread of the
 *       step of the simulation.
 */
class SimBaroBackend final : public baro::AbsBaroBackend
{
  public:
    /**
     * @brief Give a pressure, which the reads take until the next one
     * @param pressure The pressure, in Pa
     */
    void givePressure(float pressure);

  public:
    /** @brief See AbsBaroBackend */
    void start(baro::AbsBaroBackendListener &listener) override;

    /** @brief See AbsBaroBackend */
    [[nodiscard]] baro::StepResult probe() override;

    /** @brief See AbsBaroBackend */
    [[nodiscard]] baro::StepResult configure() override;

    /** @brief See AbsBaroBackend; NO_DATA before the first pressure, as a chip that has not
     * measured yet */
    [[nodiscard]] baro::StepResult read() override;

    /** @brief Nothing: a step ends within its own call, so none runs */
    void abort() override;

    /** @brief See AbsBaroBackend; no temperature, which Gazebo does not give */
    [[nodiscard]] baro::BaroMeasures measures() const override;

  private:
    /** @brief Tell the end of the step that runs
     *  @return OK, what the step returns: it started */
    [[nodiscard]] baro::StepResult endStep();

  private:
    baro::AbsBaroBackendListener *m_listener{nullptr}; ///< Given by start()
    std::optional<float> m_given;                      ///< The last pressure given
    std::optional<float> m_pressure;                   ///< That of the last read
};

} // namespace quadrille::sim
