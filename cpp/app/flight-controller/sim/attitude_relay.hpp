#pragma once

#include "attitude/services/abs_attitude_listener.hpp"

namespace quadrille::attitude
{
struct AttitudeData;
} // namespace quadrille::attitude

namespace quadrille
{

/** @brief Tells the attitude to two listeners, as attitude has only one */
class AttitudeRelay final : public attitude::AbsAttitudeListener
{
  public:
    /**
     * @brief Constructor
     * @param first Told first; must outlive the relay
     * @param second Told next; must outlive the relay
     */
    AttitudeRelay(attitude::AbsAttitudeListener &first, attitude::AbsAttitudeListener &second);

    /**
     * @brief Tell the two, one after the other
     * @note In the control loop, as each of them asks.
     * @param data The attitude
     */
    void onAttitude(const attitude::AttitudeData &data) override;

  private:
    attitude::AbsAttitudeListener &m_first;
    attitude::AbsAttitudeListener &m_second;
};

} // namespace quadrille
