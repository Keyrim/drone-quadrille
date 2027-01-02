#pragma once

#include "imu/models/vector3.hpp"
#include "rc/constants/rc_constants.hpp"
#include "rc/linux/rc_script_step.hpp"
#include "rc/models/rc_channels.hpp"

#include <array>
#include <chrono>
#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace quadrille::flight
{

/** @brief A turn that the sticks of a phase ask for, around one axis of the drone, in degrees/s */
struct ScriptedTurn
{
    float imu::Vector3::*axis; ///< The axis
    float before;              ///< The rate that the phase before asked for
    float asked;               ///< The rate that this one asks for
};

/** @brief What is checked of a phase */
enum class PhaseCheck : std::uint8_t
{
    NONE,  ///< Nothing: it only brings the drone back to a hover
    RATES, ///< The rates of the drone
    IDLE,  ///< The rates, and the rotors at the idle
    CLIMB, ///< The rates, and the height at the end
    HOVER, ///< The rates, and the speed at the end, which the next phase turns from
    CUT,   ///< The commands and the rotors, which stop: nothing controls the rates any more
};

/** @brief A phase of a scripted flight: what the radio gives, and what is expected of the drone */
struct FlightPhase
{
    std::string_view name;                          ///< For the logs
    std::chrono::milliseconds length;               ///< On the logical clock
    rc::RcChannels channels;                        ///< Those of each frame
    PhaseCheck check{PhaseCheck::RATES};            ///< What is checked
    std::optional<ScriptedTurn> turn{std::nullopt}; ///< None: no axis is asked to turn
};

/** @brief The channels of a frame, in microseconds: the four sticks and the arm switch, the others
 *         at their low end */
[[nodiscard]] constexpr rc::RcChannels channelsOf(std::uint16_t roll,
                                                  std::uint16_t pitch,
                                                  std::uint16_t throttle,
                                                  std::uint16_t yaw,
                                                  std::uint16_t armSwitch)
{
    // The channels are numbered from 1, as on the radio.
    rc::RcChannels channels{};
    channels.fill(rc::CHANNEL_MIN_US);
    channels[rc::ROLL_CHANNEL - 1] = roll;
    channels[rc::PITCH_CHANNEL - 1] = pitch;
    channels[rc::THROTTLE_CHANNEL - 1] = throttle;
    channels[rc::YAW_CHANNEL - 1] = yaw;
    channels[rc::ARM_CHANNEL - 1] = armSwitch;
    return channels;
}

// NOLINTBEGIN(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers): the widths, the
// lengths and the rates are the flight itself, each read in its row

/**
 * @brief The flight of flight-sim-check: armed, up, a turn each way around each axis, a full roll,
 *        then disarmed in the air
 *
 * The roll, the pitch, the yaw and the full roll each start from a hover, as the drag of the rotors
 * turns a drone that goes fast. Nothing holds the speed: the drone climbs, then slows down with no
 * throttle; and it leaves the roll and the pitch at about 6 m/s, on the side and down, so it leans
 * the other way with more throttle, then leans back and settles. The lengths and the throttles of
 * these phases were calculated for the drone of the model: another one needs others.
 * @note The rates and their signs are those of the docs of flight, written here and not asked of
 * its code: the check must not agree with a fault of it.
 */
inline constexpr std::array<FlightPhase, 29> SCRIPTED_FLIGHT{{
    {.name = "waits",
     .length = std::chrono::milliseconds{1500},
     .channels = channelsOf(1500, 1500, 1000, 1500, 1000)},
    {.name = "armed, on the ground",
     .length = std::chrono::milliseconds{500},
     .channels = channelsOf(1500, 1500, 1000, 1500, 2000),
     .check = PhaseCheck::IDLE},
    {.name = "climbs",
     .length = std::chrono::milliseconds{1400},
     .channels = channelsOf(1500, 1500, 1300, 1500, 2000),
     .check = PhaseCheck::CLIMB},
    {.name = "slows down",
     .length = std::chrono::milliseconds{1600},
     .channels = channelsOf(1500, 1500, 1000, 1500, 2000)},
    {.name = "hovers before the roll",
     .length = std::chrono::milliseconds{300},
     .channels = channelsOf(1500, 1500, 1143, 1500, 2000),
     .check = PhaseCheck::HOVER},
    {.name = "roll, right side down",
     .length = std::chrono::milliseconds{400},
     .channels = channelsOf(1761, 1500, 1143, 1500, 2000),
     .turn = {{.axis = &imu::Vector3::x, .before = 0.0F, .asked = 200.0F}}},
    {.name = "roll, released",
     .length = std::chrono::milliseconds{300},
     .channels = channelsOf(1500, 1500, 1143, 1500, 2000),
     .turn = {{.axis = &imu::Vector3::x, .before = 200.0F, .asked = 0.0F}}},
    {.name = "roll, left side down",
     .length = std::chrono::milliseconds{400},
     .channels = channelsOf(1239, 1500, 1143, 1500, 2000),
     .turn = {{.axis = &imu::Vector3::x, .before = 0.0F, .asked = -200.0F}}},
    {.name = "roll, released again",
     .length = std::chrono::milliseconds{300},
     .channels = channelsOf(1500, 1500, 1143, 1500, 2000),
     .turn = {{.axis = &imu::Vector3::x, .before = -200.0F, .asked = 0.0F}}},
    {.name = "leans to the left, to slow down",
     .length = std::chrono::milliseconds{160},
     .channels = channelsOf(1239, 1500, 1390, 1500, 2000),
     .check = PhaseCheck::NONE},
    {.name = "leans back from the left",
     .length = std::chrono::milliseconds{160},
     .channels = channelsOf(1761, 1500, 1390, 1500, 2000),
     .check = PhaseCheck::NONE},
    {.name = "settles after the roll",
     .length = std::chrono::milliseconds{600},
     .channels = channelsOf(1500, 1500, 1130, 1500, 2000),
     .check = PhaseCheck::NONE},
    {.name = "hovers before the pitch",
     .length = std::chrono::milliseconds{300},
     .channels = channelsOf(1500, 1500, 1143, 1500, 2000),
     .check = PhaseCheck::HOVER},
    {.name = "pitch, nose down",
     .length = std::chrono::milliseconds{400},
     .channels = channelsOf(1500, 1761, 1143, 1500, 2000),
     .turn = {{.axis = &imu::Vector3::y, .before = 0.0F, .asked = 200.0F}}},
    {.name = "pitch, released",
     .length = std::chrono::milliseconds{300},
     .channels = channelsOf(1500, 1500, 1143, 1500, 2000),
     .turn = {{.axis = &imu::Vector3::y, .before = 200.0F, .asked = 0.0F}}},
    {.name = "pitch, nose up",
     .length = std::chrono::milliseconds{400},
     .channels = channelsOf(1500, 1239, 1143, 1500, 2000),
     .turn = {{.axis = &imu::Vector3::y, .before = 0.0F, .asked = -200.0F}}},
    {.name = "pitch, released again",
     .length = std::chrono::milliseconds{300},
     .channels = channelsOf(1500, 1500, 1143, 1500, 2000),
     .turn = {{.axis = &imu::Vector3::y, .before = -200.0F, .asked = 0.0F}}},
    {.name = "leans back, to slow down",
     .length = std::chrono::milliseconds{160},
     .channels = channelsOf(1500, 1239, 1360, 1500, 2000),
     .check = PhaseCheck::NONE},
    {.name = "leans forward again",
     .length = std::chrono::milliseconds{160},
     .channels = channelsOf(1500, 1761, 1360, 1500, 2000),
     .check = PhaseCheck::NONE},
    {.name = "settles after the pitch",
     .length = std::chrono::milliseconds{400},
     .channels = channelsOf(1500, 1500, 1130, 1500, 2000),
     .check = PhaseCheck::NONE},
    {.name = "hovers before the yaw",
     .length = std::chrono::milliseconds{300},
     .channels = channelsOf(1500, 1500, 1143, 1500, 2000),
     .check = PhaseCheck::HOVER},
    {.name = "yaw, nose to the right",
     .length = std::chrono::milliseconds{400},
     .channels = channelsOf(1500, 1500, 1143, 1761, 2000),
     .turn = {{.axis = &imu::Vector3::z, .before = 0.0F, .asked = -200.0F}}},
    {.name = "yaw, released",
     .length = std::chrono::milliseconds{300},
     .channels = channelsOf(1500, 1500, 1143, 1500, 2000),
     .turn = {{.axis = &imu::Vector3::z, .before = -200.0F, .asked = 0.0F}}},
    {.name = "yaw, nose to the left",
     .length = std::chrono::milliseconds{400},
     .channels = channelsOf(1500, 1500, 1143, 1239, 2000),
     .turn = {{.axis = &imu::Vector3::z, .before = 0.0F, .asked = 200.0F}}},
    {.name = "yaw, released again",
     .length = std::chrono::milliseconds{300},
     .channels = channelsOf(1500, 1500, 1143, 1500, 2000),
     .turn = {{.axis = &imu::Vector3::z, .before = 200.0F, .asked = 0.0F}}},
    {.name = "hovers before the full roll",
     .length = std::chrono::milliseconds{300},
     .channels = channelsOf(1500, 1500, 1143, 1500, 2000),
     .check = PhaseCheck::HOVER},
    {.name = "full roll",
     .length = std::chrono::milliseconds{560},
     .channels = channelsOf(2000, 1500, 1143, 1500, 2000),
     .turn = {{.axis = &imu::Vector3::x, .before = 0.0F, .asked = 670.0F}}},
    {.name = "full roll, released",
     .length = std::chrono::milliseconds{500},
     .channels = channelsOf(1500, 1500, 1143, 1500, 2000),
     .turn = {{.axis = &imu::Vector3::x, .before = 670.0F, .asked = 0.0F}}},
    {.name = "disarmed in the air",
     .length = std::chrono::milliseconds{1000},
     .channels = channelsOf(1500, 1500, 1143, 1500, 1000),
     .check = PhaseCheck::CUT},
}};

// NOLINTEND(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers)

/**
 * @brief Get the script of a flight, for the radio that plays it
 * @param phases The phases
 * @return A step per phase, in their order, whose channels do not move
 */
[[nodiscard]] inline std::vector<rc::RcScriptStep> scriptOf(std::span<const FlightPhase> phases)
{
    std::vector<rc::RcScriptStep> steps;
    steps.reserve(phases.size());
    for (const FlightPhase &phase : phases)
    {
        steps.push_back({.name = std::string{phase.name},
                         .length = phase.length,
                         .start = phase.channels,
                         .end = phase.channels});
    }
    return steps;
}

} // namespace quadrille::flight
