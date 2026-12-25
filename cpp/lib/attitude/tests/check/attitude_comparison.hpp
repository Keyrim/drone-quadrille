#pragma once

#include "attitude/models/quaternion.hpp"

#include <act_os/clock.hpp>

#include <cstdint>
#include <optional>

namespace quadrille::attitude
{

/** @brief How far an estimated orientation is from the exact one of the same time */
struct AttitudeGap
{
    Quaternion estimated; ///< The estimated orientation
    Quaternion exact;     ///< The exact one
    float tilt{0};        ///< The angle between the two directions of up, from 0 to 180 degrees
    /** @brief The estimated heading less the exact one, from -180 to 180 degrees: the part around
     * the vertical of the turn between the two, right when the nose is at the vertical too */
    float heading{0};
};

/**
 * @brief Compare an estimated orientation with the exact one
 * @param estimated The estimated one, of norm 1
 * @param exact The exact one of the same time, of norm 1
 * @return The gap; its heading is not a number when an orientation is not
 */
[[nodiscard]] AttitudeGap gapOf(const Quaternion &estimated, const Quaternion &exact);

/**
 * @brief Compares the estimated orientations of a drone with the exact ones, each with the one of
 *        its time, whichever comes first
 * @note The orientations of one kind come in the order of their times. Of each kind, the last one
 *       only is kept: both of a time come before those of a later one.
 */
class AttitudeComparison
{
  public:
    /**
     * @brief Take an estimated orientation
     * @param time Its time
     * @param orientation The orientation, of norm 1
     * @return The gap, when the exact one of this time came before
     */
    [[nodiscard]] std::optional<AttitudeGap> addEstimated(act::os::Clock::time_point time,
                                                          const Quaternion &orientation);

    /**
     * @brief Take an exact orientation
     * @param time Its time
     * @param orientation The orientation, of norm 1
     * @return The gap, when the estimated one of this time came before
     */
    [[nodiscard]] std::optional<AttitudeGap> addExact(act::os::Clock::time_point time,
                                                      const Quaternion &orientation);

    /** @return How many exact orientations were replaced by the next one before an estimated one of
     *          their time came */
    [[nodiscard]] std::uint32_t unmatched() const;

  private:
    /** @brief An orientation, at its time */
    struct Timed
    {
        act::os::Clock::time_point time; ///< Its time
        Quaternion orientation;          ///< The orientation
    };

    std::optional<Timed> m_estimated; ///< The last estimated one
    std::optional<Timed> m_exact;     ///< The last exact one, until it is compared
    std::uint32_t m_unmatched{0};
};

} // namespace quadrille::attitude
