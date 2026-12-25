#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <numeric>
#include <vector>

namespace quadrille
{

/** @brief The figures of the waits of Gazebo, one per step, in the unit of the waits */
struct WaitFigures
{
    double mean{0};         ///< 0 when there is no wait, as the others
    double median{0};       ///< The higher of the two middle ones when their number is even
    double percentile99{0}; ///< The smallest one that 99 % of them do not pass
    double longest{0};      ///< The highest one
};

/**
 * @brief Calculate the figures of waits
 * @param waits The waits, in any order; sorted by the call
 * @return Their figures; all 0 when there is none
 */
[[nodiscard]] inline WaitFigures figuresOf(std::vector<std::int64_t> &waits)
{
    if (waits.empty())
    {
        return {};
    }
    std::ranges::sort(waits);
    const std::size_t count = waits.size();
    // The nearest rank of 99 %, rounded up, from 1.
    constexpr std::size_t PERCENT = 99;
    constexpr std::size_t WHOLE = 100;
    const std::size_t rank = ((count * PERCENT) + (WHOLE - 1)) / WHOLE;
    const double sum = std::accumulate(waits.begin(), waits.end(), 0.0);
    return {.mean = sum / static_cast<double>(count),
            .median = static_cast<double>(waits[count / 2]),
            .percentile99 = static_cast<double>(waits[rank - 1]),
            .longest = static_cast<double>(waits.back())};
}

} // namespace quadrille
