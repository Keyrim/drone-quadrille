#pragma once

#include "telemetry/models/channel_spec.hpp"

#include <array>
#include <span>

namespace quadrille::attitude
{

/** @brief The value of a count of an angle, in degrees */
inline constexpr float ANGLE_SCALE = 0.01F;

/** @brief The channels of a group of angles: kept by the groups, not copied. The heading, from 0 to
 *         under 360, is counted from 180, so that a count holds it */
inline constexpr std::array<telemetry::ChannelSpec, 3> ANGLE_CHANNELS{
    {{.name = "roll", .unit = "deg", .scale = ANGLE_SCALE},
     {.name = "pitch", .unit = "deg", .scale = ANGLE_SCALE},
     {.name = "heading", .unit = "deg", .scale = ANGLE_SCALE, .offset = 180.0F}}};

/** @brief The first two: a lean, with no heading */
inline constexpr std::span<const telemetry::ChannelSpec, 2> LEAN_CHANNELS{
    std::span{ANGLE_CHANNELS}.first<2>()};

} // namespace quadrille::attitude
