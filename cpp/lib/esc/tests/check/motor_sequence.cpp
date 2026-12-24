#include "motor_sequence.hpp"

#include "esc/models/esc_commands.hpp"

#include <array>
#include <chrono>
#include <cstddef>
#include <string_view>

namespace quadrille::esc
{

namespace
{

    using std::chrono::milliseconds;

    constexpr std::array<float, ESC_OUTPUTS> STOPPED{};

    /** @brief The first stop: the ESC arms, and beeps */
    constexpr milliseconds ARMING{3000};

    constexpr milliseconds ALONE{2000};
    constexpr milliseconds BETWEEN_TWO{1000};
    constexpr milliseconds ALL{2000};
    constexpr milliseconds CLIMB{1000};

    /** @brief The four motors at a level */
    std::array<float, ESC_OUTPUTS> allAt(float level)
    {
        std::array<float, ESC_OUTPUTS> levels{};
        levels.fill(level);
        return levels;
    }

} // namespace

MotorSequence sequenceOf(const std::array<std::string_view, ESC_OUTPUTS> &names,
                         float level,
                         float climbLevel)
{
    MotorSequence sequence{};
    std::size_t phase = 0;
    sequence.at(phase++) = {.name = "stopped", .duration = ARMING, .levels = STOPPED};
    for (std::size_t motor = 0; motor < ESC_OUTPUTS; ++motor)
    {
        std::array<float, ESC_OUTPUTS> alone{};
        alone.at(motor) = level;
        sequence.at(phase++) = {.name = names.at(motor), .duration = ALONE, .levels = alone};
        sequence.at(phase++) = {.name = "stopped", .duration = BETWEEN_TWO, .levels = STOPPED};
    }
    sequence.at(phase++) = {.name = "the four", .duration = ALL, .levels = allAt(level)};
    sequence.at(phase) = {.name = "the four, to climb",
                          .duration = climbLevel > 0.0F ? CLIMB : milliseconds{0},
                          .levels = allAt(climbLevel)};
    sequence.back() = {.name = "stopped", .duration = milliseconds::max(), .levels = STOPPED};
    return sequence;
}

std::size_t phaseAt(const MotorSequence &sequence, std::chrono::milliseconds elapsed)
{
    std::size_t index = 0;
    while (index + 1 < sequence.size() && elapsed >= sequence.at(index).duration)
    {
        elapsed -= sequence.at(index).duration;
        ++index;
    }
    return index;
}

} // namespace quadrille::esc
