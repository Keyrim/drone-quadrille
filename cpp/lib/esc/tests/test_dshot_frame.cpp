#include "esc/models/esc_commands.hpp"
#include "esc/utilities/dshot_frame.hpp"

#include <gtest/gtest.h>

#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>

namespace quadrille::esc
{

namespace
{

    /** The frame of an output, read back from the slots of a burst: 210 for a 1, 105 for a 0 */
    std::uint16_t frameIn(const DshotBurst &burst, std::size_t output)
    {
        unsigned frame{0};
        for (std::size_t slot = 0; slot < 16; ++slot) // NOLINT(*-magic-numbers): the bits
        {
            const std::uint16_t ticks = burst.at((slot * ESC_OUTPUTS) + output);
            EXPECT_TRUE(ticks == DSHOT_ONE_TICKS || ticks == DSHOT_ZERO_TICKS) << "slot " << slot;
            frame = (frame << 1U) | (ticks == DSHOT_ONE_TICKS ? 1U : 0U);
        }
        return static_cast<std::uint16_t>(frame);
    }

    /** The frame of a value that asks, by the contract of the ESC: the value, the telemetry bit at
     *  1, then the exclusive or of the three groups of 4 bits of these 12 */
    std::uint16_t askingFrameOf(std::uint16_t value)
    {
        const unsigned data = (static_cast<unsigned>(value) << 1U) | 1U;
        // NOLINTNEXTLINE(*-magic-numbers): the groups of 4 bits
        const unsigned checksum = (data ^ (data >> 4U) ^ (data >> 8U)) & 0xFU;
        return static_cast<std::uint16_t>((data << 4U) | checksum);
    }

    /** A request on one output of a command gives its frame that asks, changes nothing else, and
     *  is taken back whole */
    void expectOnlyARequest(std::size_t output, float command)
    {
        DshotBurst first{};
        writeBurst({command, command, command, command}, first);
        DshotBurst asking = first;
        setRequest(asking, output, true);

        EXPECT_EQ(frameIn(asking, output), askingFrameOf(dshotValueOf(command)))
            << "output " << output + 1 << ", command " << command;
        for (std::size_t other = 0; other < ESC_OUTPUTS; ++other)
        {
            if (other != output)
            {
                EXPECT_EQ(frameIn(asking, other), frameIn(first, other)) << "other " << other + 1;
            }
        }
        setRequest(asking, output, false);
        EXPECT_EQ(asking, first);
    }

} // namespace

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

TEST(DshotFrameTest, KnownFramesWithARequest)
{
    // The commands of the values 48, 0, 2047 and 1046
    DshotBurst burst{};
    writeBurst({1e-6F, 0.0F, 1.0F, 0.4992F}, burst);
    for (std::size_t output = 0; output < ESC_OUTPUTS; ++output)
    {
        setRequest(burst, output, true);
    }
    EXPECT_EQ(frameIn(burst, 0), 0x0617);
    EXPECT_EQ(frameIn(burst, 1), 0x0011);
    EXPECT_EQ(frameIn(burst, 2), 0xFFFF);
    EXPECT_EQ(frameIn(burst, 3), 0x82D7);
}

TEST(DshotFrameTest, ARequestChangesNoValueAndNoOtherOutput)
{
    for (std::size_t output = 0; output < ESC_OUTPUTS; ++output)
    {
        for (int i = 0; i <= 2047; ++i)
        {
            expectOnlyARequest(output, static_cast<float>(i) / 2047.0F);
            ASSERT_FALSE(HasFailure()) << "output " << output + 1 << ", command " << i;
        }
    }
}

TEST(DshotFrameTest, ARequestSetTwiceIsSetOnce)
{
    DshotBurst first{};
    writeBurst({0.0F, 0.25F, 0.5F, 1.0F}, first);

    DshotBurst once = first;
    setRequest(once, 1, true);
    DshotBurst twice = once;
    setRequest(twice, 1, true);
    EXPECT_EQ(twice, once);

    DshotBurst none = first;
    setRequest(none, 1, false);
    EXPECT_EQ(none, first);
}

// NOLINTEND(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers)

} // namespace quadrille::esc
