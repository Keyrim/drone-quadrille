#include "attitude/services/kalman_filter.hpp"

#include "attitude/constants/control_settings.hpp"
#include "attitude/constants/filter_settings.hpp"
#include "attitude/constants/kalman_settings.hpp"
#include "attitude/models/filter_sample.hpp"
#include "attitude/models/quaternion.hpp"
#include "attitude/services/error_covariance.hpp"
#include "attitude/types/field_result.hpp"
#include "attitude/utilities/are_stopped.hpp"
#include "imu/models/vector3.hpp"
#include "imu/utilities/vector3_math.hpp"
#include "motor/models/motor_thrusts.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <optional>

namespace quadrille::attitude
{

namespace
{

    using Matrix = ErrorCovariance::Matrix;
    using Row = ErrorCovariance::Row;

    constexpr std::size_t ORIENTATION = ErrorCovariance::ORIENTATION;
    constexpr std::size_t OFFSET = ErrorCovariance::OFFSET;
    constexpr std::size_t SPEED = ErrorCovariance::SPEED;
    constexpr std::size_t AXES = 3;

    /** @brief The mean of the four thrusts */
    float meanOf(const motor::MotorThrusts &thrusts)
    {
        constexpr float MOTORS = 4.0F;
        return (thrusts.frontRight + thrusts.rearLeft + thrusts.frontLeft + thrusts.rearRight) /
               MOTORS;
    }

    /** @brief The sum of the speeds of the four rotors, each as a share of the highest */
    float speedsOf(const motor::MotorThrusts &thrusts)
    {
        return std::sqrt(thrusts.frontRight) + std::sqrt(thrusts.rearLeft) +
               std::sqrt(thrusts.frontLeft) + std::sqrt(thrusts.rearRight);
    }

    /** @brief The three values of a row from a place on */
    imu::Vector3 partOf(const Row &row, std::size_t place)
    {
        return {.x = row[place], .y = row[place + 1], .z = row[place + 2]};
    }

    /** @brief Put a vector in a row, from a place on */
    void put(Row &row, std::size_t place, const imu::Vector3 &vector)
    {
        row[place] = vector.x;
        row[place + 1] = vector.y;
        row[place + 2] = vector.z;
    }

    /** @brief Add to a part of a matrix the one that gives a × of a vector */
    void addCross(Matrix &matrix, std::size_t row, std::size_t column, const imu::Vector3 &a)
    {
        matrix[row][column + 1] -= a.z;
        matrix[row][column + 2] += a.y;
        matrix[row + 1][column] += a.z;
        matrix[row + 1][column + 2] -= a.x;
        matrix[row + 2][column] -= a.y;
        matrix[row + 2][column + 1] += a.x;
    }

    /** @brief A value held within MOST_OFFSET, on either side */
    float held(float offset)
    {
        return std::clamp(offset, -MOST_OFFSET, MOST_OFFSET);
    }

} // namespace

KalmanFilter::KalmanFilter(float drag)
    : m_drag(drag)
{
}

FieldResult KalmanFilter::start(const imu::Vector3 &acceleration,
                                const std::optional<imu::Vector3> &field)
{
    m_offset = {};
    m_speed = {};
    m_gathered = {};
    m_hasTakenOff = false;
    Row variances{};
    for (std::size_t axis = 0; axis < AXES; ++axis)
    {
        variances[ORIENTATION + axis] = FIRST_ORIENTATION_VARIANCE;
        variances[OFFSET + axis] = FIRST_OFFSET_VARIANCE;
        variances[SPEED + axis] = FIRST_SPEED_VARIANCE;
    }
    m_covariance.reset(variances);
    return m_orientation.start(acceleration, field);
}

void KalmanFilter::step(const FilterSample &sample)
{
    m_hasTakenOff = !areStopped(sample.thrusts) &&
                    (m_hasTakenOff || meanOf(sample.thrusts) > TAKE_OFF_THROTTLE);

    const imu::Vector3 rate = addScaled(sample.angularRate, -1.0F, m_offset);
    // What is measured less the gravity makes the speed, seen from axes that turn.
    const imu::Vector3 gravity = addScaled({}, GRAVITY, m_orientation.up());
    const imu::Vector3 climb = addScaled(sample.acceleration, -1.0F, gravity);
    m_speed = addScaled(m_speed, sample.span, addScaled(climb, -1.0F, cross(rate, m_speed)));
    m_orientation.turn(addScaled({}, sample.span, rate), sample.span);

    ++m_gathered.samples;
    m_gathered.span += sample.span;
    m_gathered.rate = addScaled(m_gathered.rate, 1.0F, rate);
    m_gathered.acceleration = addScaled(m_gathered.acceleration, 1.0F, sample.acceleration);
    const float drag = m_drag * speedsOf(sample.thrusts);
    m_gathered.drag += drag;
    m_gathered.dragged = addScaled(m_gathered.dragged, drag, m_speed);
    if (m_gathered.samples < UPDATE_SAMPLES)
    {
        return;
    }
    moveErrors();
    Errors errors{};
    if (measure(errors))
    {
        correct(errors);
    }
    m_gathered = {};
}

FieldResult KalmanFilter::takeField(const imu::Vector3 &field)
{
    return m_orientation.takeField(field);
}

Quaternion KalmanFilter::orientation() const
{
    return m_orientation.orientation();
}

imu::Vector3 KalmanFilter::learntOffset() const
{
    return m_offset;
}

bool KalmanFilter::hasNorth() const
{
    return m_orientation.hasNorth();
}

imu::Vector3 KalmanFilter::speed() const
{
    return m_speed;
}

const ErrorCovariance &KalmanFilter::covariance() const
{
    return m_covariance;
}

void KalmanFilter::moveErrors()
{
    const float span = m_gathered.span;
    const imu::Vector3 turned =
        addScaled({}, -span / static_cast<float>(m_gathered.samples), m_gathered.rate);
    Matrix transition{};
    Row growth{};
    for (std::size_t axis = 0; axis < AXES; ++axis)
    {
        transition[ORIENTATION + axis][ORIENTATION + axis] = 1.0F;
        transition[OFFSET + axis][OFFSET + axis] = 1.0F;
        transition[SPEED + axis][SPEED + axis] = 1.0F;
        // An offset not taken off turns the orientation the other way.
        transition[ORIENTATION + axis][OFFSET + axis] = -span;
        growth[ORIENTATION + axis] = ORIENTATION_GROWTH * span;
        growth[OFFSET + axis] = OFFSET_GROWTH * span;
        growth[SPEED + axis] = SPEED_GROWTH * span;
    }
    // The errors are seen from axes that turn; and a tilt that is off takes a part of the gravity
    // for a speed that grows.
    addCross(transition, ORIENTATION, ORIENTATION, turned);
    addCross(transition, SPEED, SPEED, turned);
    addCross(transition, SPEED, ORIENTATION, addScaled({}, -span * GRAVITY, m_orientation.up()));
    addCross(transition, SPEED, OFFSET, addScaled({}, -span, m_speed));
    m_covariance.move(transition, growth);
}

bool KalmanFilter::measure(Errors &errors)
{
    const float share = 1.0F / static_cast<float>(m_gathered.samples);
    const imu::Vector3 acceleration = addScaled({}, share, m_gathered.acceleration);
    if (m_hasTakenOff)
    {
        // Across the rotors, only their drag is measured, which the speed makes: that of the same
        // samples, as it goes around a drone that turns.
        const float drag = share * m_gathered.drag;
        const imu::Vector3 dragged = addScaled({}, share, m_gathered.dragged);
        Row alongX{};
        alongX[SPEED] = -drag;
        take(alongX, acceleration.x + dragged.x, DRAG_DEVIATION, errors);
        Row alongY{};
        alongY[SPEED + 1] = -drag;
        take(alongY, acceleration.y + dragged.y, DRAG_DEVIATION, errors);
        // A drone climbs for a while only: its speed along the vertical is about 0.
        const imu::Vector3 up = m_orientation.up();
        Row climb{};
        put(climb, ORIENTATION, cross(m_speed, up));
        put(climb, SPEED, up);
        take(climb, -dot(up, m_speed), CLIMB_DEVIATION, errors);
        return true;
    }
    if (std::fabs(norm(acceleration) - GRAVITY) >= GRAVITY_TOLERANCE * GRAVITY)
    {
        return false;
    }
    const std::array<float, AXES> speeds{m_speed.x, m_speed.y, m_speed.z};
    for (std::size_t axis = 0; axis < AXES; ++axis)
    {
        Row still{};
        still[SPEED + axis] = 1.0F;
        take(still, -speeds[axis], REST_DEVIATION, errors);
    }
    return true;
}

void KalmanFilter::take(const Row &seen, float value, float deviation, Errors &errors)
{
    const Row gain = m_covariance.take(seen, deviation * deviation);
    // The measures before it say a part of it already.
    float left = value;
    for (std::size_t k = 0; k < ErrorCovariance::SIZE; ++k)
    {
        left -= seen[k] * errors[k];
    }
    for (std::size_t k = 0; k < ErrorCovariance::SIZE; ++k)
    {
        errors[k] += gain[k] * left;
    }
}

void KalmanFilter::correct(const Errors &errors)
{
    // Never around the vertical: the heading is that of the compass.
    const imu::Vector3 up = m_orientation.up();
    const imu::Vector3 turn = partOf(errors, ORIENTATION);
    m_orientation.turn(addScaled(turn, -dot(turn, up), up), 0.0F);
    const imu::Vector3 offset = addScaled(m_offset, 1.0F, partOf(errors, OFFSET));
    m_offset = {.x = held(offset.x), .y = held(offset.y), .z = held(offset.z)};
    m_speed = addScaled(m_speed, 1.0F, partOf(errors, SPEED));
}

} // namespace quadrille::attitude
