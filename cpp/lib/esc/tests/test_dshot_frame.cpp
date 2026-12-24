#include "esc/models/esc_commands.hpp"
#include "esc/utilities/dshot_frame.hpp"

#include <gtest/gtest.h>

#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>

namespace quadrille::esc
{

// NOLINTBEGIN(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers): the commands,
// their DShot values and frames, and the ticks and slots of the bursts

TEST(DshotFrameTest, KnownFrames)
{
    EXPECT_EQ(dshotFrameOf(0), 0x0000);
    EXPECT_EQ(dshotFrameOf(48), 0x0606);
    EXPECT_EQ(dshotFrameOf(1046), 0x82C6);
    EXPECT_EQ(dshotFrameOf(2047), 0xFFEE);
}

TEST(DshotFrameTest, ValuesOfTheCommands)
{
    EXPECT_EQ(dshotValueOf(0.0F), 0);
    EXPECT_EQ(dshotValueOf(1e-6F), 48);
    EXPECT_EQ(dshotValueOf(std::numeric_limits<float>::denorm_min()), 48);
    EXPECT_EQ(dshotValueOf(0.25F), 548);
    EXPECT_EQ(dshotValueOf(1.0F), 2047);
}

TEST(DshotFrameTest, NeverASpecialCommand)
{
    constexpr int STEPS{100'000};
    std::uint16_t previous{48};
    for (int i = 1; i <= STEPS; ++i)
    {
        const std::uint16_t value = dshotValueOf(static_cast<float>(i) / static_cast<float>(STEPS));
        ASSERT_GE(value, previous) << "step " << i;
        ASSERT_LE(value, 2047) << "step " << i;
        previous = value;
    }
}

TEST(DshotFrameTest, BurstOfFourOutputs)
{
    DshotBurst burst{};
    burst.fill(9999);
    writeBurst({0.0F, 1.0F, 0.0F, 0.0F}, burst); // the output 2 sends 0xFFEE
    EXPECT_EQ(burst[0], 105);                    // slot 0, output 1: a 0
    EXPECT_EQ(burst[1], 210);                    // slot 0, output 2: a 1
    EXPECT_EQ(burst[(11 * 4) + 1], 105);         // the telemetry bit
    EXPECT_EQ(burst[(15 * 4) + 1], 105);         // the last bit of 0xFFEE
    for (std::size_t i = 16 * ESC_OUTPUTS; i < burst.size(); ++i)
    {
        EXPECT_EQ(burst[i], 0);
    }
}

TEST(DshotFrameTest, EachOutputItsOwnFrame)
{
    // The commands of the values 48, 0, 2047 and 1046, and the frames of these values
    constexpr EscCommands COMMANDS{1e-6F, 0.0F, 1.0F, 0.4992F};
    constexpr std::array<std::uint16_t, ESC_OUTPUTS> FRAMES{0x0606, 0x0000, 0xFFEE, 0x82C6};
    DshotBurst burst{};
    writeBurst(COMMANDS, burst);
    for (std::size_t output = 0; output < ESC_OUTPUTS; ++output)
    {
        for (std::size_t slot = 0; slot < 16; ++slot)
        {
            const bool one = ((FRAMES.at(output) >> (15 - slot)) & 1) != 0;
            EXPECT_EQ(burst.at((slot * ESC_OUTPUTS) + output), one ? 210 : 105)
                << "output " << output + 1 << ", slot " << slot;
        }
    }
}

// NOLINTEND(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers)

} // namespace quadrille::esc
