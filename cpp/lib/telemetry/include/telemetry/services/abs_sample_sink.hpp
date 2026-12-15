#pragma once

#include "telemetry/models/queued_sample.hpp"

#include <cstdint>

namespace quadrille::telemetry
{

/**
 * @brief Where the groups push the samples they keep
 * @note Both methods are called with the lock of the driver held, by the group that decided the
 *       sample under that same hold: they take no lock.
 */
class AbsSampleSink
{
  public:
    /**
     * @brief Keep a sample for the thread of telemetry
     * @param sample The sample; copied
     * @note Never waits for datalink. A sample that finds no place is counted lost.
     */
    virtual void push(const QueuedSample &sample) = 0;

    /**
     * @brief Count samples that were lost before they were pushed
     * @param samples The number of samples lost
     */
    virtual void countLost(std::uint32_t samples) = 0;

  protected:
    /** @brief Not destroyed through this interface */
    ~AbsSampleSink() = default;
};

} // namespace quadrille::telemetry
