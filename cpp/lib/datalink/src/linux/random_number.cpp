#include "datalink/linux/random_number.hpp"

#include <chrono>
#include <cstdint>
#include <exception>
#include <random>

namespace quadrille::datalink
{

namespace
{

    /** @brief The bits of a draw of the random device */
    constexpr unsigned DRAW_BITS = 32;

    /** @brief The mask of one draw */
    constexpr std::uint64_t DRAW_MASK = 0xFFFFFFFF;

} // namespace

std::uint64_t drawRandomNumber()
{
    // std::random_device throws when the OS has no source of randomness (CPP-5): turned into a
    // number from the clock.
    try
    {
        std::random_device device;
        const std::uint64_t high = device();
        const std::uint64_t low = device();
        return (high << DRAW_BITS) | (low & DRAW_MASK);
    }
    catch (const std::exception &)
    {
        return static_cast<std::uint64_t>(
            std::chrono::steady_clock::now().time_since_epoch().count());
    }
}

} // namespace quadrille::datalink
