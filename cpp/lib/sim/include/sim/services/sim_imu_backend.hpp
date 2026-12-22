#pragma once

#include "imu/models/imu_measures.hpp"
#include "imu/models/vector3.hpp"
#include "imu/services/abs_imu_backend.hpp"
#include "imu/types/step_result.hpp"

#include <optional>

namespace quadrille::imu
{
class AbsImuBackendListener;
} // namespace quadrille::imu

namespace quadrille::sim
{

/**
 * @brief The IMU and the compass of a simulated drone: what Gazebo measured, given by SimManager
 * @note Each step ends OK, within its own call: a simulated chip never fails. Everything is called
 *       from the thread of the step of the simulation.
 */
class SimImuBackend final : public imu::AbsImuBackend
{
  public:
    /**
     * @brief Give a sample, which is the data ready; the next read takes its values
     * @note Ignored before start().
     * @param measures The angular rate and the acceleration, in the axes of the drone
     */
    void giveSample(const imu::ImuMeasures &measures);

    /**
     * @brief Give a field of the compass: the next read is one of its turns
     * @param field The magnetic field, in microtesla, in the axes of the drone
     */
    void giveField(const imu::Vector3 &field);

  public:
    /** @brief See AbsImuBackend; always OK */
    [[nodiscard]] StartResult start(imu::AbsImuBackendListener &listener) override;

    /** @brief See AbsImuBackend */
    [[nodiscard]] imu::StepResult probe() override;

    /** @brief See AbsImuBackend */
    [[nodiscard]] imu::StepResult configure() override;

    /** @brief See AbsImuBackend; a turn of the compass when a field came since the last read */
    [[nodiscard]] imu::StepResult read() override;

    /** @brief Nothing: a step ends within its own call, so none runs */
    void abort() override;

    /** @brief See AbsImuBackend */
    [[nodiscard]] imu::ImuMeasures measures() const override;

    /** @brief See AbsImuBackend */
    [[nodiscard]] bool isCompassTurn() const override;

    /** @brief See AbsImuBackend */
    [[nodiscard]] std::optional<imu::Vector3> magneticField() const override;

    /** @brief See AbsImuBackend; always OK */
    [[nodiscard]] imu::StepResult compassResult() const override;

  private:
    /** @brief Tell the end of the step that runs
     *  @return OK, what the step returns: it started */
    [[nodiscard]] imu::StepResult endStep();

  private:
    imu::AbsImuBackendListener *m_listener{nullptr}; ///< Given by start()
    imu::ImuMeasures m_given;                        ///< The last sample given
    imu::ImuMeasures m_measures;                     ///< Those of the last read
    std::optional<imu::Vector3> m_givenField;        ///< A field that no read took yet
    std::optional<imu::Vector3> m_field; ///< That of the last turn since the last configure
    bool m_isCompassTurn{false};         ///< Whether the last read took a field
};

} // namespace quadrille::sim
