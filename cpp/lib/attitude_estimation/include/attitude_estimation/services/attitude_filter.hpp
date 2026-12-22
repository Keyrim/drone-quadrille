#pragma once

#include "attitude_estimation/models/quaternion.hpp"
#include "imu/models/vector3.hpp"

#include <cstdint>
#include <optional>

namespace quadrille::attitude_estimation
{

/**
 * @brief The orientation of the drone: it follows the gyroscope, and is pulled slowly towards what
 *        the gravity and the north say
 * @note No clock, no log and no thread: it is given the measures of imu, calibrated, in the axes of
 *       the drone, and the span between them. Its settings are in filter_settings.hpp.
 */
class AttitudeFilter
{
  public:
    /** @brief What became of a field */
    enum class FieldResult : std::uint8_t
    {
        OK,                ///< It corrected the heading
        NORM_OUT_OF_RANGE, ///< Refused: it is not the field of the Earth
        TOO_VERTICAL,      ///< Refused: too little of it is horizontal to give the north
        NONE               ///< None was given
    };

  public:
    /**
     * @brief Start from the measures of a still drone, at any angle; what was known is forgotten
     * @param acceleration The acceleration, in m/s^2, not zero: up
     * @param field The magnetic field, in microtesla, if any: the north. With none, or one that
     *        takeField() would refuse, the heading is 0 until the first field taken
     * @return What became of the field
     */
    FieldResult start(const imu::Vector3 &acceleration, const std::optional<imu::Vector3> &field);

    /**
     * @brief Turn the orientation by a sample of the IMU
     * @param angularRate The angular rate, in rad/s
     * @param acceleration The acceleration, in m/s^2: corrects the roll and the pitch, and the
     *        offset learnt, while its norm is that of the gravity
     * @param span The time since the sample before, in seconds
     */
    void step(const imu::Vector3 &angularRate, const imu::Vector3 &acceleration, float span);

    /**
     * @brief Correct the heading by a field, and the heading only: a turn around the vertical,
     *        whatever the field is
     * @note The first one taken since a start without one gives the heading at once.
     * @param field The magnetic field, in microtesla
     * @return OK, or why it was refused, the orientation then unchanged
     */
    [[nodiscard]] FieldResult takeField(const imu::Vector3 &field);

    /** @return The orientation, of norm 1 */
    [[nodiscard]] Quaternion orientation() const;

    /** @return The offset of the gyroscope learnt since the start, in rad/s: to be taken off an
     *          angular rate */
    [[nodiscard]] imu::Vector3 learntOffset() const;

    /** @return Whether a field gave the heading since the start */
    [[nodiscard]] bool hasNorth() const;

  private:
    Quaternion m_orientation;
    imu::Vector3 m_offset;        ///< The learnt offset, in rad/s
    std::uint32_t m_steps{0};     ///< The steps since the start, up to FIRST_STEPS
    float m_spanSinceField{0.0F}; ///< Since the last field given, taken or not, in seconds
    bool m_hasNorth{false};
};

} // namespace quadrille::attitude_estimation
