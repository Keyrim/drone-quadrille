#pragma once

#include <cstdint>

// The settings of KalmanFilter, beside the gravity, its tolerance and the most of the offset, which
// are in filter_settings.hpp. TBD: tuned from the ground; blocked by params.
namespace quadrille::attitude
{

/** @brief The drag of the rotors: the deceleration for a speed of 1 m/s across them, in 1/s, for a
 *         sum of the square roots of the four thrusts of 1. That of the simulated drone */
inline constexpr float DRAG = 0.3226F;

/** @brief The samples between two corrections: the orientation turns at each sample, and its
 *         errors, which move slowly, are followed at 100 Hz */
inline constexpr std::uint32_t UPDATE_SAMPLES = 10;

/** @brief The variance of each error at a start: about 1 degree for the orientation, 0.6 degrees/s
 *         for the offset of the gyroscope, 1 cm/s for the speed */
inline constexpr float FIRST_ORIENTATION_VARIANCE = 3e-4F; // rad^2
inline constexpr float FIRST_OFFSET_VARIANCE = 1e-4F;      // (rad/s)^2
inline constexpr float FIRST_SPEED_VARIANCE = 1e-4F;       // (m/s)^2

/** @brief What a second adds to the variance of each error: the noise of the sensors, and what the
 *         calculation leaves out */
inline constexpr float ORIENTATION_GROWTH = 1e-6F; // rad^2/s
inline constexpr float OFFSET_GROWTH = 1e-8F;      // (rad/s)^2/s
inline constexpr float SPEED_GROWTH = 1e-3F;       // (m/s)^2/s

/** @brief How far off the drag is as a measure of the speed, in m/s^2: its noise, and its model */
inline constexpr float DRAG_DEVIATION = 0.15F;

/** @brief How fast a drone in flight climbs or falls, in m/s, when nothing else is known of it: a
 *         measure of 0 off by as much */
inline constexpr float CLIMB_DEVIATION = 5.0F;

/** @brief How fast a drone at rest on the ground moves, in m/s */
inline constexpr float REST_DEVIATION = 0.02F;

/** @brief The corrections in a row that must measure the gravity, the motors cut or before the
 *         take-off, before the drone is taken for at rest: 0.1 s. Cut in the air, it measures the
 *         gravity too for a moment, while its rotors slow down */
inline constexpr std::uint32_t REST_CORRECTIONS = 10;

} // namespace quadrille::attitude
