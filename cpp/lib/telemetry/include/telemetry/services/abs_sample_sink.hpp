#pragma once

#include <act_os/clock.hpp>

#include <cstddef>
#include <cstdint>
#include <span>

namespace quadrille::telemetry
{

/**
 * @brief Where the groups put the samples they keep
 * @note Both methods are called with the lock of telemetry held, by the group that decided the
 *       sample under that same hold: they take no lock.
 */
class AbsSampleSink
{
  public:
    /**
     * @brief Take a sample to send, its counts written by the caller
     * @param time The time of the sample, logical
     * @param group The index of its group
     * @param channels The channels of its group, at least 1
     * @return The place of its counts, two bytes for each of the `channels`, to fill with
     *         writeCounts() before the lock is released; empty when no place is left, the sample
     *         then counted lost by the sink
     * @note Never waits for datalink.
     */
    virtual std::span<std::byte> reserve(act::os::Clock::time_point time,
                                         std::uint8_t group,
                                         std::uint8_t channels) = 0;

    /**
     * @brief Count samples that were lost before a place was asked for them
     * @param samples The number of samples lost
     */
    virtual void countLost(std::uint32_t samples) = 0;

  protected:
    /** @brief Not destroyed through this interface */
    ~AbsSampleSink() = default;
};

} // namespace quadrille::telemetry
