#pragma once

#include "imu/models/vector3.hpp"
#include "rc/models/rc_channels.hpp"

#include <array>
#include <chrono>
#include <cstdint>
#include <optional>
#include <string_view>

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
    RATES, ///< The rates of the drone
    IDLE,  ///< The rates, and the rotors at the idle
    CLIMB, ///< The rates, and the height at the end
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
    constexpr std::uint16_t LOW = 1000;
    rc::RcChannels channels{};
    channels.fill(LOW);
    channels[0] = roll;
    channels[1] = pitch;
    channels[2] = throttle;
    channels[3] = yaw;
    channels[4] = armSwitch;
    return channels;
}

// NOLINTBEGIN(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers): the widths, the
// lengths and the rates are the flight itself, each read in its row

/**
 * @brief The flight of flight-sim-check: armed, up, a turn each way around each axis, a full roll,
 *        then disarmed in the air
 * @note The rates and their signs are those of the docs of flight, written here and not asked of
 * its code: the check must not agree with a fault of it.
 */
inline constexpr std::array<FlightPhase, 19> SCRIPTED_FLIGHT{{
    {.name = "waits",
     .length = std::chrono::milliseconds{1500},
     .channels = channelsOf(1500, 1500, 1000, 1500, 1000)},
    {.name = "armed, on the ground",
     .length = std::chrono::milliseconds{500},
     .channels = channelsOf(1500, 1500, 1000, 1500, 2000),
     .check = PhaseCheck::IDLE},
    {.name = "climbs",
     .length = std::chrono::milliseconds{1200},
     .channels = channelsOf(1500, 1500, 1300, 1500, 2000),
     .check = PhaseCheck::CLIMB},
    {.name = "hovers",
     .length = std::chrono::milliseconds{300},
     .channels = channelsOf(1500, 1500, 1143, 1500, 2000)},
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

} // namespace quadrille::flight
