#pragma once

#include <cstdint>

namespace quadrille::sim
{

/** @brief What a frame of Gazebo says */
enum class StepFrameKind : std::uint8_t
{
    STEP,        ///< A step of the physics
    WORLD_RESET, ///< The link ends: the world is reset
    TOO_LATE     ///< The link ends: the answer did not come in time
};

} // namespace quadrille::sim
