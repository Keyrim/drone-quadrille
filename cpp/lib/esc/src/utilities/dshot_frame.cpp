#include "esc/utilities/dshot_frame.hpp"

#include "esc/models/esc_commands.hpp"

#include <cmath>
#include <cstddef>
#include <cstdint>

namespace quadrille::esc
{

namespace
{

    /** The values of a turning motor: below the first are motor stop and the special commands */
    constexpr std::uint16_t FIRST_THROTTLE_VALUE{48};
    constexpr std::uint16_t LAST_THROTTLE_VALUE{2047};

    constexpr std::size_t FRAME_BITS{16};
    constexpr unsigned CHECKSUM_BITS{4};
    constexpr unsigned CHECKSUM_MASK{0xF};

    /** The slot of the telemetry bit, after the 11 bits of the value */
    constexpr std::size_t REQUEST_SLOT{11};
    /** The slot of the last bit of the checksum, the one that the telemetry bit changes */
    constexpr std::size_t REQUEST_CHECKSUM_SLOT{FRAME_BITS - 1};

    /** Turns the 1 of a slot into a 0, and back */
    void flip(std::uint16_t &ticks)
    {
        ticks = ticks == DSHOT_ONE_TICKS ? DSHOT_ZERO_TICKS : DSHOT_ONE_TICKS;
    }

} // namespace

std::uint16_t dshotValueOf(float command)
{
    if (command <= 0.0F)
    {
        return 0;
    }
    constexpr auto SPAN{static_cast<float>(LAST_THROTTLE_VALUE - FIRST_THROTTLE_VALUE)};
    return static_cast<std::uint16_t>(FIRST_THROTTLE_VALUE + std::lround(command * SPAN));
}

std::uint16_t dshotFrameOf(std::uint16_t value)
{
    // The value, then the telemetry bit at 0
    const unsigned data = static_cast<unsigned>(value) << 1U;
    // The exclusive or of the three groups of 4 bits of the data
    const unsigned checksum =
        (data ^ (data >> CHECKSUM_BITS) ^ (data >> (2U * CHECKSUM_BITS))) & CHECKSUM_MASK;
    return static_cast<std::uint16_t>((data << CHECKSUM_BITS) | checksum);
}

void writeBurst(const EscCommands &commands, DshotBurst &burst)
{
    burst.fill(0);
    for (std::size_t output = 0; output < ESC_OUTPUTS; ++output)
    {
        const unsigned frame = dshotFrameOf(dshotValueOf(commands.at(output)));
        for (std::size_t slot = 0; slot < FRAME_BITS; ++slot)
        {
            const bool one = ((frame >> (FRAME_BITS - 1 - slot)) & 1U) != 0U;
            burst.at((slot * ESC_OUTPUTS) + output) = one ? DSHOT_ONE_TICKS : DSHOT_ZERO_TICKS;
        }
    }
}

void setRequest(DshotBurst &burst, std::size_t output, bool isAsking)
{
    std::uint16_t &request = burst.at((REQUEST_SLOT * ESC_OUTPUTS) + output);
    if ((request == DSHOT_ONE_TICKS) == isAsking)
    {
        return;
    }
    // The telemetry bit is the bit 0 of the data: it changes the bit 0 of the checksum only
    flip(request);
    flip(burst.at((REQUEST_CHECKSUM_SLOT * ESC_OUTPUTS) + output));
}

} // namespace quadrille::esc
