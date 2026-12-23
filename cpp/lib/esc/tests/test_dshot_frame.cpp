#include "esc/models/esc_commands.hpp"
#include "esc/utilities/dshot_frame.hpp"

#include <gtest/gtest.h>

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

// NOLINTEND(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers)

} // namespace quadrille::esc
