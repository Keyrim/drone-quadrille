#pragma once

#include "attitude/services/attitude_manager.hpp"
#include "attitude/services/null_attitude_listener.hpp"
#include "attitude/types/attitude_event.hpp"
#include "baro/services/baro_manager.hpp"
#include "baro/services/null_baro_listener.hpp"
#include "baro/types/baro_event.hpp"
#include "esc/services/esc_manager.hpp"
#include "imu/services/imu_manager.hpp"
#include "imu/types/imu_event.hpp"
#include "motor/services/motor_manager.hpp"
#include "sim/services/step_active_object.hpp"
#include "time/types/clocks.hpp"

#include <cstdint>
#include <optional>

namespace quadrille::diag
{
class DiagManager;
} // namespace quadrille::diag

namespace quadrille::sim
{
class SimManager;
} // namespace quadrille::sim

namespace quadrille::telemetry
{
class TelemetryNode;
} // namespace quadrille::telemetry

namespace quadrille
{

/**
 * @brief The components of the simulated drone: esc and motor, which turn its motors, then imu,
 *        baro and attitude, which take its sensors, with their objects, which the steps of the
 *        simulation run
 * @note It must be destroyed before the tree of telemetry, where its managers hold groups, and only
 *       once SimManager::stop() returned.
 */
class FlightComponents
{
  public:
    /** @brief What start() answers */
    enum class StartResult : std::uint8_t
    {
        OK,          ///< The five managers and the three objects are started
        NO_ESC,      ///< esc did not start: neither did motor, attitude, imu and baro
        NO_MOTOR,    ///< motor did not start: neither did attitude, imu and baro
        NO_ATTITUDE, ///< attitude did not start: neither did imu and baro
        NO_IMU,      ///< imu did not start: neither did baro
        NO_BARO,     ///< baro did not start
    };

    /**
     * @brief Constructor
     * @param clocks The timer managers; must outlive the components
     * @param diag The logs; must outlive the components
     * @param sim The simulated sensors, motors and steps; must outlive the components
     */
    FlightComponents(time::Clocks clocks, diag::DiagManager &diag, sim::SimManager &sim);

    /**
     * @brief Start esc, then motor, which have no object, then attitude, then its object, then
     *        imu and baro the same way, each once the one before succeeded (CPP-21): the order of
     *        the board, so that the columns of the CSV files come in the same one
     * @note Called once. A sensor that gives nothing is no failure: SimManager::silentTopics()
     *       tells it.
     * @param parent The node of telemetry that attitude, imu and baro make their nodes under,
     *        before the first configuration of telemetry is applied
     * @return OK, or the first step that failed, its reason logged
     */
    [[nodiscard]] StartResult start(telemetry::TelemetryNode &parent);

    /** @brief Start the steps of the simulation, which run the three objects from now on; called
     *         once, when start() answered OK */
    void startSteps();

  private:
    time::Clocks m_clocks;
    diag::DiagManager &m_diag;
    sim::SimManager &m_sim;

    // The queues before the managers, which post to them until they are destroyed.
    sim::StepActiveObject<imu::ImuEvent, imu::ImuManager::QUEUE_CAPACITY> m_imuEvents;
    sim::StepActiveObject<baro::BaroEvent, baro::BaroManager::QUEUE_CAPACITY> m_baroEvents;
    sim::StepActiveObject<attitude::AttitudeEvent, attitude::AttitudeManager::QUEUE_CAPACITY>
        m_attitudeEvents;

    // Nothing takes the attitude nor the pressure yet: they are published only.
    attitude::NullAttitudeListener m_attitudeListener;
    baro::NullBaroListener m_baroListener;

    // Made by start(), each once what it is given started.
    std::optional<esc::EscManager> m_esc;
    std::optional<motor::MotorManager> m_motor;
    std::optional<attitude::AttitudeManager> m_attitude;
    std::optional<imu::ImuManager> m_imu;
    std::optional<baro::BaroManager> m_baro;
};

} // namespace quadrille
