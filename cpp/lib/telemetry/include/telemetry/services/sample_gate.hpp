#pragma once

#include <act_os/clock.hpp>

#include <cstdint>

namespace quadrille::telemetry
{

/**
 * @brief Keeps or drops the samples of one group by its rate
 * @note The one place that computes a period from the time of a sample: the periods are those of
 *       the logical clock, so that groups at one rate keep the same times.
 */
class SampleGate
{
  public:
    /**
     * @brief Decide if a sample is kept
     * @param time The time of the sample, on the logical clock
     * @param appliedHz The rate of the group; 0 keeps nothing
     * @param naturalHz The rate at which the group is published
     * @return True at or above the natural rate; false at 0 Hz; below, true for the first sample
     *         of each period of 1 s / appliedHz on the logical clock, counted from its time zero
     *         (floor division, so a negative time falls in its period)
     * @note A new appliedHz starts the periods again.
     */
    [[nodiscard]] bool keep(act::os::Clock::time_point time,
                            std::uint16_t appliedHz,
                            std::uint16_t naturalHz);

  private:
    std::uint16_t m_hz{0};
    bool m_hasPeriod{false};
    std::int64_t m_period{0};
};

} // namespace quadrille::telemetry
