#pragma once

#include "attitude/services/abs_attitude_listener.hpp"
#include "flight_record.hpp"

#include <gz/msgs/model.pb.h>
#include <gz/msgs/pose_v.pb.h>

#include <chrono>
#include <mutex>
#include <string>
#include <string_view>

namespace quadrille::attitude
{
struct AttitudeData;
} // namespace quadrille::attitude

namespace quadrille
{

/**
 * @brief Keeps what is seen of the drone in a flight: the rates of attitude, the speeds of the
 *        rotors and the position that Gazebo gives
 * @note It points at nothing, so that the subscribers that write to it may share it: gz-transport
 *       may still hand it a message once unsubscribed, and it lives until that call returns.
 */
class FlightRecorder final : public attitude::AbsAttitudeListener
{
  public:
    /**
     * @brief Constructor
     * @param drone The name of the drone in the world
     */
    explicit FlightRecorder(std::string_view drone);

    /** @copydoc attitude::AbsAttitudeListener::onAttitude */
    void onAttitude(const attitude::AttitudeData &data) override;

    /** @brief Take the joints of the drone, a message of ROTORS_TOPIC, from the thread of
     *         gz-transport */
    void onRotors(const gz::msgs::Model &model);

    /** @brief Take the exact poses of the world, that of the drone among them, from the same
     *         thread */
    void onPoses(const gz::msgs::Pose_V &poses);

    /** @return What was seen so far; its phases, its commands and the counts of its samples are
     * left empty */
    [[nodiscard]] flight::FlightRecord record() const;

    /** @return How fast the time of Gazebo went from the first rate to the last one, against that
     * of the laptop; 0 without two rates */
    [[nodiscard]] double realTimeFactor() const;

  private:
    const std::string m_drone;

    mutable std::mutex m_mutex; ///< Held by each access to what follows
    flight::FlightRecord m_record;
    std::chrono::steady_clock::time_point m_firstRate; ///< When the first rate came
    std::chrono::steady_clock::time_point m_lastRate;  ///< When the last one did
};

} // namespace quadrille
