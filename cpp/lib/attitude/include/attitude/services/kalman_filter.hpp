#pragma once

#include "attitude/constants/kalman_settings.hpp"
#include "attitude/models/filter_sample.hpp"
#include "attitude/models/quaternion.hpp"
#include "attitude/services/abs_attitude_filter.hpp"
#include "attitude/services/error_covariance.hpp"
#include "attitude/services/tracked_orientation.hpp"
#include "attitude/types/field_result.hpp"
#include "imu/models/vector3.hpp"
#include "motor/models/motor_thrusts.hpp"

#include <cstdint>
#include <optional>

namespace quadrille::attitude
{

/**
 * @brief The Kalman filter: it follows the speed of the drone too, which the drag of the rotors
 *        tells, and so knows what of the acceleration is not the gravity
 * @note Its errors are nine: those of the orientation, of the offset of the gyroscope and of the
 *       speed (ErrorCovariance). The north is that of TrackedOrientation. Its settings are in
 *       kalman_settings.hpp; the drag must be that of the drone.
 */
class KalmanFilter final : public AbsAttitudeFilter
{
  public:
    /**
     * @brief Constructor
     * @param drag The drag of the rotors, as DRAG, more than 0
     */
    explicit KalmanFilter(float drag = DRAG);

  public:
    FieldResult start(const imu::Vector3 &acceleration,
                      const std::optional<imu::Vector3> &field) override;

    void step(const FilterSample &sample) override;

    [[nodiscard]] FieldResult takeField(const imu::Vector3 &field) override;

    [[nodiscard]] Quaternion orientation() const override;

    [[nodiscard]] imu::Vector3 learntOffset() const override;

    [[nodiscard]] bool hasNorth() const override;

    /** @return The speed in the air, in m/s, in the axes of the drone; along the thrust, it is
     * little more than a guess */
    [[nodiscard]] imu::Vector3 speed() const;

    /** @return How sure the filter is of what it knows */
    [[nodiscard]] const ErrorCovariance &covariance() const;

  private:
    /** @brief What the samples since the last correction add up to */
    struct Gathered
    {
        std::uint32_t samples{0};  ///< How many
        float span{0};             ///< Their time, in seconds
        imu::Vector3 rate;         ///< The sum of their rates, less the offset, in rad/s
        imu::Vector3 acceleration; ///< The sum of their accelerations, in m/s^2
        float drag{0};             ///< The sum of the drags that their thrusts make, in 1/s
        imu::Vector3 dragged;      ///< The sum of the speeds, each by its drag, in m/s^2
    };

    /** @brief What the measures of a correction say of each error, the ones taken so far */
    using Errors = ErrorCovariance::Row;

    /** @brief Follow the errors over the samples gathered */
    void moveErrors();

    /**
     * @brief Take what the samples gathered measure, by where the drone is
     * @param errors What the measures say of each error
     * @return Whether there was one
     */
    [[nodiscard]] bool measure(Errors &errors);

    /**
     * @brief Take one measure
     * @param seen How much of each error it sees
     * @param value What it says of them, together
     * @param deviation How far off it is
     * @param errors What the measures say of each error
     */
    void take(const ErrorCovariance::Row &seen, float value, float deviation, Errors &errors);

    /** @brief Take the errors off what is known */
    void correct(const Errors &errors);

  private:
    float m_drag;
    TrackedOrientation m_orientation;
    imu::Vector3 m_offset; ///< The learnt offset, in rad/s
    imu::Vector3 m_speed;  ///< In m/s, in the axes of the drone
    ErrorCovariance m_covariance;
    Gathered m_gathered;
    bool m_isFlying{false}; ///< Whether it had taken off at the last sample, and was not cut
    /** @brief How many corrections in a row measured the gravity on the ground, up to
     *         REST_CORRECTIONS */
    std::uint32_t m_stillCorrections{0};
};

} // namespace quadrille::attitude
