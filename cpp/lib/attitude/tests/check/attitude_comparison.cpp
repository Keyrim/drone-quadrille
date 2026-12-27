#include "attitude_comparison.hpp"

#include "attitude/constants/filter_settings.hpp"
#include "attitude/models/quaternion.hpp"
#include "attitude/utilities/rotations.hpp"
#include "imu/models/vector3.hpp"

#include <act_os/clock.hpp>

#include <cmath>
#include <cstdint>
#include <optional>

namespace quadrille::attitude
{

namespace
{

    constexpr float FULL_TURN = 360.0F; ///< In degrees

} // namespace

AttitudeGap gapOf(const Quaternion &estimated, const Quaternion &exact)
{
    constexpr imu::Vector3 up{.z = 1.0F};
    // Up in the axes of the drone, for each: the heading does not count in it.
    const imu::Vector3 a = rotate(inverse(estimated), up);
    const imu::Vector3 b = rotate(inverse(exact), up);
    // From the chord, right near 0 where the cosine is not.
    const float chord = std::hypot(a.x - b.x, a.y - b.y, a.z - b.z);
    const float tilt = 2.0F * std::asin(std::fmin(chord / 2.0F, 1.0F)) / RADIANS;
    // The part around the vertical of the turn from the exact one to the estimated one; the heading
    // is clockwise.
    const Quaternion turn = product(estimated, inverse(exact));
    const float heading = -std::remainder(2.0F * std::atan2(turn.z, turn.w) / RADIANS, FULL_TURN);
    return {.estimated = estimated, .exact = exact, .tilt = tilt, .heading = heading};
}

std::optional<AttitudeGap> AttitudeComparison::addEstimated(act::os::Clock::time_point time,
                                                            const Quaternion &orientation)
{
    m_estimated = Timed{.time = time, .orientation = orientation};
    if (!m_exact.has_value() || m_exact->time != time)
    {
        return std::nullopt;
    }
    const AttitudeGap gap = gapOf(orientation, m_exact->orientation);
    m_exact.reset();
    return gap;
}

std::optional<AttitudeGap> AttitudeComparison::addExact(act::os::Clock::time_point time,
                                                        const Quaternion &orientation)
{
    if (m_exact.has_value())
    {
        ++m_unmatched;
        m_exact.reset();
    }
    if (m_estimated.has_value() && m_estimated->time == time)
    {
        return gapOf(m_estimated->orientation, orientation);
    }
    m_exact = Timed{.time = time, .orientation = orientation};
    return std::nullopt;
}

std::uint32_t AttitudeComparison::unmatched() const
{
    return m_unmatched;
}

} // namespace quadrille::attitude
