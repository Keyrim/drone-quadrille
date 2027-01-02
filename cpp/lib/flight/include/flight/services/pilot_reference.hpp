#pragma once

#include "flight/types/flight_mode.hpp"
#include "rc/models/rc_sticks.hpp"

#include <act_foundation/services/abs_service.hpp>
#include <act_os/mutex.hpp>

#include <optional>

namespace quadrille::attitude
{
class AttitudeManager;
} // namespace quadrille::attitude

namespace quadrille::flight
{

/**
 * @brief The sticks of the pilot, given to attitude while it is started: as rates in acro, by
 *        setpointOf(), and as angles in angle, by angleSetpointOf()
 * @note It decides nothing: it is told when to start, in which mode, and when to stop.
 * @note Its calls may come from several threads, never from an interrupt. A mutex holds the mode,
 *       the last sticks and the setpoint given, and nothing else: a call waits for another one
 *       during the calculation of a setpoint at most.
 */
class PilotReference final : public act::foundation::AbsService
{
  public:
    /**
     * @brief Constructor
     * @param attitude What takes the setpoints; must outlive the reference
     */
    explicit PilotReference(attitude::AttitudeManager &attitude);

    /** @brief Nothing special */
    ~PilotReference() override = default;

  public:
    /**
     * @brief Nothing to start: the reference is stopped until start()
     * @return true
     */
    bool init() override;

    /**
     * @brief Keep the sticks of a frame, and give their setpoint if started
     * @param sticks The sticks
     */
    void take(const rc::RcSticks &sticks);

    /**
     * @brief Give the setpoint of the last sticks, then that of each frame, in a mode
     * @note Once it returns, no setpoint of another mode is given.
     * @param mode The mode, until stop() or the next start
     */
    void start(FlightMode mode);

    /** @brief Give nothing more: once it returns, attitude keeps the last setpoint given */
    void stop();

    /** @return The mode that it was started in: that of the flight; empty while stopped */
    [[nodiscard]] std::optional<FlightMode> mode() const;

  private:
    /** @brief Give attitude the setpoint of the last sticks, if started; the mutex is held */
    void give();

  private:
    attitude::AttitudeManager &m_attitude;

    mutable act::os::Mutex m_mutex;   ///< Held by each call, until its setpoint is given
    std::optional<FlightMode> m_mode; ///< Empty while stopped
    rc::RcSticks m_sticks;            ///< Those of the last frame; at rest before the first
};

} // namespace quadrille::flight
