#pragma once

#include "esc/models/esc_commands.hpp"

#include <act_os/clock.hpp>

#include <gz/msgs/model.pb.h>

#include <array>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <mutex>
#include <optional>
#include <string_view>

namespace quadrille
{

/** @brief The topic of the joints of the drone of Gazebo, its rotors */
inline constexpr std::string_view ROTORS_TOPIC = "/quad/rotors";

/** @brief The speed under which a rotor is stopped, in rad/s */
inline constexpr double STOPPED_BELOW = 1.0;

/** @brief A speed per rotor, in rad/s of the rotor, without its direction */
using RotorSpeeds = std::array<double, esc::ESC_OUTPUTS>;

/** @brief The speeds heard while a window was open */
struct HeardSpeeds
{
    std::uint32_t count{0}; ///< The messages heard, those of a time that stands still left out
    RotorSpeeds lowest{};   ///< Of each rotor; meaningless when count is 0
    RotorSpeeds highest{};  ///< The same
};

/** @brief How the rotors stopped */
enum class StopResult : std::uint8_t
{
    OK,            ///< Each one is stopped, in time
    STILL_TURNING, ///< One still turned RotorWatch::STOP_TIME later
    PAUSED,        ///< The time of the speeds stands still: it cannot be told
    SILENT,        ///< No speed came any more
};

/** @brief Whether each rotor is stopped */
[[nodiscard]] bool areStopped(const RotorSpeeds &speeds);

/**
 * @brief Get the speeds of the rotors from a message of ROTORS_TOPIC
 * @param model The joints of the drone
 * @return The speeds, in the order of the model; none when a rotor is not in the message
 */
[[nodiscard]] std::optional<RotorSpeeds> rotorSpeedsOf(const gz::msgs::Model &model);

/**
 * @brief The speeds of the rotors, as Gazebo publishes them
 * @note It points at nothing, so that the subscriber that writes to it may share it: gz-transport
 *       may still hand it a message once unsubscribed, and it lives until that call returns.
 */
class RotorWatch
{
  public:
    /** @brief How long the rotors may take to stop, in the time of Gazebo */
    static constexpr std::chrono::seconds STOP_TIME{1};

    /** @brief How long, on the clock of the laptop, no speed may come before Gazebo is taken to be
     *         gone, or, in waitForStop(), their time may stand still before it is taken to be
     *         paused */
    static constexpr std::chrono::seconds SPEEDS_SILENCE{2};

  public:
    /** @brief Take the joints of the drone, from the thread of gz-transport */
    void onRotors(const gz::msgs::Model &model);

    /** @brief Keep, from now on, the lowest and the highest speed of each rotor */
    void openWindow();

    /** @return What was heard since openWindow(), nothing when it was not called */
    [[nodiscard]] HeardSpeeds closeWindow();

    /** @brief Wait for the first speeds, SPEEDS_SILENCE at most; @return Whether they came */
    [[nodiscard]] bool waitForSpeeds();

    /** @return Whether no speed came for SPEEDS_SILENCE; after waitForSpeeds() */
    [[nodiscard]] bool isSilent() const;

    /** @return The time of the last speeds, in the time of Gazebo */
    [[nodiscard]] act::os::Clock::time_point lastTime() const;

    /**
     * @brief Wait for each rotor to be stopped, STOP_TIME at most after a time, both in the time of
     *        the messages: the logical clock stands still once the simulation is stopped
     * @note It gives up when that time stands still for SPEEDS_SILENCE.
     * @param from The time of the speeds when the stop was asked
     * @param speeds Set to the last speeds heard
     * @param taken Set to the time, from from, of the first speeds with each rotor stopped, or of
     *        the last ones when one still turns
     * @return Whether they stopped
     */
    [[nodiscard]] StopResult waitForStop(act::os::Clock::time_point from,
                                         RotorSpeeds &speeds,
                                         std::chrono::milliseconds &taken);

  private:
    /** @brief isSilent(), the mutex held */
    [[nodiscard]] bool isSilentNow() const;

  private:
    mutable std::mutex m_mutex;      ///< Held by each access to what follows
    std::condition_variable m_heard; ///< Told at each speeds
    RotorSpeeds m_last{};
    act::os::Clock::time_point m_lastTime;
    /** @brief When the last speeds came, on the clock of the laptop; none before the first */
    std::optional<std::chrono::steady_clock::time_point> m_arrival;
    /** @brief The time of the first speeds since which each rotor is stopped; none while one
     *         turns */
    std::optional<act::os::Clock::time_point> m_stoppedSince;
    std::optional<HeardSpeeds> m_window;
};

} // namespace quadrille
