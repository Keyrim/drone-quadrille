#pragma once

#include "attitude/types/attitude_state.hpp"
#include "flight/types/arming_condition.hpp"
#include "flight/types/flight_event.hpp"
#include "rc/models/rc_switches.hpp"

#include <optional>

namespace quadrille::flight
{

/**
 * @brief What the events of flight have said last of the radio, of the attitude and of the tilt,
 * and so the first condition missing to arm
 * @note It keeps and answers; whether the drone arms is decided by FlightTransitions.
 */
class ArmingConditions
{
  public:
    /**
     * @brief Keep what an event says; one that says nothing of the conditions changes nothing
     * @param event The event
     */
    void take(const FlightEvent &event);

    /**
     * @brief Get the first condition missing to arm
     * @return RADIO without the switches of a frame of the link, else ATTITUDE, THROTTLE or TILT,
     * in this order; empty if none is missing. Never ARM_SWITCH: whether the gesture is fresh is a
     * state of FlightTransitions
     */
    [[nodiscard]] std::optional<ArmingCondition> firstMissing() const;

    /** @return The state of the attitude */
    [[nodiscard]] attitude::AttitudeState attitudeState() const;

  private:
    std::optional<rc::RcSwitches> m_switches; ///< The last ones; empty until those of a link
    attitude::AttitudeState m_attitude{attitude::AttitudeState::STARTING}; ///< The last one told
    bool m_isLevel{false};                                                 ///< The last one told
};

} // namespace quadrille::flight
