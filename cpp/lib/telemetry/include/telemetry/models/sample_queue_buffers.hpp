#pragma once

#include "telemetry/constants/telemetry_constants.hpp"
#include "telemetry/services/sample_queue.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <span>

namespace quadrille::telemetry
{

/** @brief The memory of the two queues of samples of a drone */
struct SampleQueueStorage
{
    std::span<std::int16_t> first;  ///< The words of one queue
    std::span<std::int16_t> second; ///< The words of the other
};

/**
 * @brief The memory of the two queues of samples of a drone, of the size a program chooses, held
 *        by value
 * @note Made before the manager it is given to, and outliving it.
 * @tparam SIZE The size of each of the two queues, in bytes
 */
template <std::size_t SIZE>
class SampleQueueBuffers
{
    static_assert(SIZE % sizeof(std::int16_t) == 0, "a queue is a whole number of halfwords");
    static_assert(SIZE >= SampleQueue::HEADER_SIZE + (sizeof(std::int16_t) * MAX_CHANNELS),
                  "a sample of MAX_CHANNELS channels must fit an empty queue");
    static_assert(SIZE / sizeof(std::int16_t) <= std::numeric_limits<std::uint16_t>::max(),
                  "a queue counts its halfwords on 16 bits");

  public:
    /**
     * @brief Get the memory to give to the manager
     * @return The words of the two queues
     */
    [[nodiscard]] SampleQueueStorage storage()
    {
        return SampleQueueStorage{.first = m_first, .second = m_second};
    }

  private:
    std::array<std::int16_t, SIZE / sizeof(std::int16_t)> m_first{};
    std::array<std::int16_t, SIZE / sizeof(std::int16_t)> m_second{};
};

} // namespace quadrille::telemetry
