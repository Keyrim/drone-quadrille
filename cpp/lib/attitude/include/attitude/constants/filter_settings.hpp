#pragma once

#include <cstdint>
#include <numbers>

// The settings of ComplementaryFilter, and of the compass of TrackedOrientation. TBD: tuned from
// the ground; blocked by params.
namespace quadrille::attitude
{

/** @brief The radians in a degree */
inline constexpr float RADIANS = std::numbers::pi_v<float> / 180.0F;

/** @brief The gravity, in m/s^2 */
inline constexpr float GRAVITY = 9.81F;

/** @brief How far the norm of the acceleration may be from the gravity, as a share of it: farther,
 *         the drone accelerates */
inline constexpr float GRAVITY_TOLERANCE = 0.05F;

/** @brief The steps after a start with the first gains, 10 s: the drone is still, on the ground */
inline constexpr std::uint32_t FIRST_STEPS = 10'000;

/** @brief The share of the gap to the gravity corrected in a second, in the first steps */
inline constexpr float FIRST_GRAVITY_GAIN = 1.0F;

/** @brief The same, after: slow, as the thrust of a flight is taken for the gravity */
inline constexpr float GRAVITY_GAIN = 0.2F;

/** @brief What the learnt offset of the gyroscope takes of the gap to the gravity in a second, in
 *         rad/s for a radian, in the first steps */
inline constexpr float FIRST_OFFSET_GAIN = 0.1F;

/** @brief The same, after */
inline constexpr float OFFSET_GAIN = 0.01F;

/** @brief The cosine of 5 degrees, the farthest from the gravity that an offset is learnt: beyond,
 *         the gap comes from a wrong start */
inline constexpr float LEAST_LEARNING_COS = 0.9961947F;

/** @brief The most that is learnt on each axis, in rad/s: more is a calibration to do again */
inline constexpr float MOST_OFFSET = 3.0F * RADIANS;

/** @brief The share of the gap to the north corrected in a second */
inline constexpr float NORTH_GAIN = 0.5F;

/** @brief The longest span that a field corrects the heading for, in seconds: after a silence of
 *         the compass, its first field closes a twentieth of the gap at most, and not all of it */
inline constexpr float MOST_FIELD_SPAN = 0.1F;

/** @brief The least norm of a field taken, in microtesla: the field of the Earth is 25 to 65 */
inline constexpr float LEAST_FIELD = 25.0F;

/** @brief The most norm of a field taken, in microtesla */
inline constexpr float MOST_FIELD = 65.0F;

/** @brief The least horizontal part of a field taken, in microtesla: less gives no north */
inline constexpr float LEAST_HORIZONTAL_FIELD = 10.0F;

} // namespace quadrille::attitude
