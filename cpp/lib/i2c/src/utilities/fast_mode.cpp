#include "i2c/utilities/fast_mode.hpp"

#include "i2c/models/fast_mode_timing.hpp"

#include <cstdint>

namespace quadrille::i2c::timing
{
namespace
{

    constexpr std::uint32_t MIN_CLOCK_HZ = 4'000'000;
    constexpr std::uint32_t MAX_CLOCK_HZ = 42'000'000;
    constexpr std::uint32_t MHZ = 1'000'000;
    /// 3 x 400 kHz: in fast mode with DUTY 0, one SCL period is 3 CCR periods of the clock
    constexpr std::uint32_t CCR_DIVIDER_HZ = 1'200'000;
    /// 300 ns of the clock: clock x 300 ns = clock x 3 / 10^7
    constexpr std::uint32_t TRISE_NUMERATOR = 3;
    constexpr std::uint32_t TRISE_DENOMINATOR = 10'000'000;

} // namespace

FastModeTiming fastMode(std::uint32_t pclk1Hz)
{
    if (pclk1Hz < MIN_CLOCK_HZ)
    {
        return {.result = FastModeTiming::Result::CLOCK_TOO_SLOW, .freq = 0, .ccr = 0, .trise = 0};
    }
    if (pclk1Hz > MAX_CLOCK_HZ)
    {
        return {.result = FastModeTiming::Result::CLOCK_TOO_FAST, .freq = 0, .ccr = 0, .trise = 0};
    }
    return {.result = FastModeTiming::Result::OK,
            .freq = pclk1Hz / MHZ,
            .ccr = (pclk1Hz + CCR_DIVIDER_HZ - 1) / CCR_DIVIDER_HZ,
            .trise = ((pclk1Hz * TRISE_NUMERATOR) / TRISE_DENOMINATOR) + 1};
}

} // namespace quadrille::i2c::timing
