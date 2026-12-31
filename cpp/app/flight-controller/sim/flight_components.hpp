#pragma once

#include "attitude/services/attitude_manager.hpp"
#include "attitude/types/attitude_event.hpp"
#include "attitude_relay.hpp"
#include "baro/services/baro_manager.hpp"
#include "baro/services/null_baro_listener.hpp"
#include "baro/types/baro_event.hpp"
#include "esc/services/esc_manager.hpp"
#include "flight/services/flight_inbox.hpp"
#include "flight/services/flight_manager.hpp"
#include "flight/services/null_flight_listener.hpp"
#include "flight/types/flight_event.hpp"
#include "imu/services/imu_manager.hpp"
#include "imu/types/imu_event.hpp"
#include "motor/services/motor_manager.hpp"
#include "rc/services/rc_manager.hpp"
#include "rc/types/rc_event.hpp"
#include "sim/services/step_active_object.hpp"
#include "stick_relay.hpp"
#include "time/types/clocks.hpp"

#include <array>
#include <cstdint>
#include <optional>

namespace quadrille::attitude
{
class AbsAttitudeFilter;
class AbsAttitudeListener;
} // namespace quadrille::attitude

namespace quadrille::diag
{
class DiagManager;
} // namespace quadrille::diag

namespace quadrille::esc
{
class AbsEscBackend;
} // namespace quadrille::esc

namespace quadrille::rc
{
class AbsRcBackend;
class AbsRcListener;
} // namespace quadrille::rc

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
 * @brief The components of the simulated drone: esc and motor, which turn its motors, imu, baro and
 *        attitude, which take its sensors, flight, which arms it, and rc, which takes the radio
 *        and whose sticks Gazebo shows, with their objects, which the steps of the simulation run
 * @note It must be destroyed before the tree of telemetry, where its managers hold groups, and only
 *       once SimManager::stop() returned and the backend of the radio tells rc nothing more: the
 *       steps, and the thread of that backend, call what it owns.
 */
class FlightComponents
{
  public:
    /** @brief What start() answers */
    enum class StartResult : std::uint8_t
    {
        OK,          ///< The seven managers and the five objects are started
        NO_ESC,      ///< esc did not start: neither did any other
        NO_MOTOR,    ///< motor did not start: neither did attitude, imu, baro, flight and rc
        NO_ATTITUDE, ///< attitude did not start: neither did imu, baro, flight and rc
        NO_IMU,      ///< imu did not start: neither did baro, flight and rc
        NO_BARO,     ///< baro did not start: neither did flight and rc
        NO_FLIGHT,   ///< flight did not start: neither did rc
        NO_RC,       ///< rc did not start
    };

    /**
     * @brief Constructor
     * @param clocks The timer managers; must outlive the components
     * @param diag The logs; must outlive the components
     * @param sim The simulated sensors and steps; must outlive the components
     * @param motors Where esc sends its commands: SimManager::escBackend(), or what passes them on
     *        to it; must outlive the components
     * @param radio Where rc takes its frames; must outlive the components
     * @param filter What makes the orientation of the drone; must outlive the components
     * @param listener Told each attitude after flight, in a step; must outlive the components
     * @param observed A second filter, whose angles are published only; nullptr for none, else it
     *        must outlive the components
     */
    FlightComponents(time::Clocks clocks,
                     diag::DiagManager &diag,
                     sim::SimManager &sim,
                     esc::AbsEscBackend &motors,
                     rc::AbsRcBackend &radio,
                     attitude::AbsAttitudeFilter &filter,
                     attitude::AbsAttitudeListener &listener,
                     attitude::AbsAttitudeFilter *observed = nullptr);

    /**
     * @brief Start esc, then motor, which have no object, then attitude, then its object, then
     *        imu, baro, flight and rc the same way, each once the one before succeeded (CPP-21):
     *        the order of the board, so that the columns of the CSV files come in the same one
     * @note Called once. rc is the last: the backend of the radio, which it starts, calls it from
     *       then on. A pilot without a radio is no failure: the motors stay cut.
     * @param parent The node of telemetry that attitude, imu, baro, flight and rc make their nodes
     *        under, before the first configuration of telemetry is applied
     * @return OK, or the first step that failed, its reason logged
     */
    [[nodiscard]] StartResult start(telemetry::TelemetryNode &parent);

    /** @brief Start the steps of the simulation, which run the five objects from now on, the sticks
     *         and the switches before the measures that they control; called once, when start()
     *         answered OK */
    void startSteps();

    /**
     * @brief Get how many samples of the IMU were written over before attitude took them
     * @note From any thread, once start() returned.
     * @return The samples lost since the start; 0 when attitude was not made
     */
    [[nodiscard]] std::uint32_t overwrittenSamples() const;

  private:
    time::Clocks m_clocks;
    diag::DiagManager &m_diag;
    sim::SimManager &m_sim;
    esc::AbsEscBackend &m_motors;
    rc::AbsRcBackend &m_radio;
    attitude::AbsAttitudeFilter &m_filter;
    attitude::AbsAttitudeListener &m_attitudeListener;
    attitude::AbsAttitudeFilter *m_observed; ///< nullptr for none

    // The queues before the managers, which post to them until they are destroyed.
    sim::StepActiveObject<rc::RcEvent, rc::RcManager::QUEUE_CAPACITY> m_rcEvents;
    sim::StepActiveObject<flight::FlightEvent, flight::FlightManager::QUEUE_CAPACITY>
        m_flightEvents;
    sim::StepActiveObject<imu::ImuEvent, imu::ImuManager::QUEUE_CAPACITY> m_imuEvents;
    sim::StepActiveObject<baro::BaroEvent, baro::BaroManager::QUEUE_CAPACITY> m_baroEvents;
    sim::StepActiveObject<attitude::AttitudeEvent, attitude::AttitudeManager::QUEUE_CAPACITY>
        m_attitudeEvents;

    baro::NullBaroListener m_baroListener; ///< Nothing takes the pressure yet: it is published only
    flight::NullFlightListener m_flightListener; ///< A simulated drone has no LED to show its state

    // Made by start(), each once what it is given started.
    std::optional<esc::EscManager> m_esc;
    std::optional<motor::MotorManager> m_motor;
    std::optional<flight::FlightInbox> m_flightInbox;
    std::optional<AttitudeRelay> m_attitudeRelay; ///< The inbox, then the listener of the program
    std::optional<attitude::AttitudeManager> m_attitude;
    std::optional<imu::ImuManager> m_imu;
    std::optional<baro::BaroManager> m_baro;
    std::optional<flight::FlightManager> m_flight;
    StickRelay m_stickRelay;
    std::array<rc::AbsRcListener *, 2> m_rcListeners{}; ///< flight, set once it started, first: the
                                                        ///< sticks are shown after they fly
    std::optional<rc::RcManager> m_rc;
};

} // namespace quadrille
