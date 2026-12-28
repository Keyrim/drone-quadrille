#include "esc/models/esc_commands.hpp"
#include "esc/services/dshot_pacer.hpp"
#include "esc/services/dshot_request.hpp"
#include "esc/utilities/dshot_frame.hpp"

#include <gtest/gtest.h>

#include <cstddef>
#include <cstdint>
#include <vector>

namespace quadrille::esc
{

// NOLINTBEGIN(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers): the outputs, the
// commands, and the ticks and slots of the bursts

namespace
{

    /** Two commands, told apart on every output */
    constexpr EscCommands COMMANDS{0.25F, 0.5F, 0.75F, 1.0F};
    constexpr EscCommands OTHER_COMMANDS{1.0F, 0.75F, 0.5F, 0.25F};

    /** The burst of a command, with no request */
    DshotBurst burstFor(const EscCommands &commands)
    {
        DshotBurst burst{};
        writeBurst(commands, burst);
        return burst;
    }

    /** The burst of a command, one of its outputs asked */
    DshotBurst askingBurstFor(const EscCommands &commands, std::size_t output)
    {
        DshotBurst burst = burstFor(commands);
        setRequest(burst, output, true);
        return burst;
    }

    /** Plays the backend: the pacer, its bursts, the request, and what leaves on the lines */
    struct Lines
    {
        DshotPacer pacer;
        DshotBurst stops = burstFor(EscCommands{});
        DshotBurst first{};
        DshotBurst second{};
        DshotRequest request;
        std::vector<DshotBurst> left; ///< A copy of each burst, as its frame starts

        DshotBurst &burstOf(DshotPacer::Frame frame)
        {
            switch (frame)
            {
                case DshotPacer::Frame::FIRST:
                    return first;
                case DshotPacer::Frame::SECOND:
                    return second;
                case DshotPacer::Frame::NONE:
                case DshotPacer::Frame::STOPS:
                    break;
            }
            return stops;
        }

        void start(DshotPacer::Frame frame)
        {
            if (frame == DshotPacer::Frame::NONE)
            {
                return;
            }
            request.onStart(burstOf(frame));
            left.push_back(burstOf(frame));
        }

        void end()
        {
            request.onOver();
            start(pacer.onFrameEnd());
        }

        void beat()
        {
            request.onOver();
            start(pacer.onBeat());
        }

        void send(const EscCommands &commands)
        {
            writeBurst(commands, burstOf(pacer.beginWrite()));
            start(pacer.commit());
        }

        /** The outputs whose telemetry bit is 1 in the frame i that left */
        [[nodiscard]] std::vector<std::size_t> asked(std::size_t i) const
        {
            std::vector<std::size_t> outputs;
            for (std::size_t output = 0; output < ESC_OUTPUTS; ++output)
            {
                if (left.at(i).at((11 * ESC_OUTPUTS) + output) == DSHOT_ONE_TICKS)
                {
                    outputs.push_back(output);
                }
            }
            return outputs;
        }
    };

    using Outputs = std::vector<std::size_t>;

} // namespace

TEST(DshotRequestTest, NothingAskedByDefault)
{
    Lines lines;
    lines.send(COMMANDS);
    lines.end();
    for (int beat = 0; beat < 5; ++beat)
    {
        lines.beat();
        lines.end();
    }
    ASSERT_EQ(lines.left.size(), 6U);
    for (std::size_t i = 0; i < lines.left.size(); ++i)
    {
        EXPECT_EQ(lines.asked(i), Outputs{}) << "frame " << i;
    }
}

TEST(DshotRequestTest, AsksInTheNextFrameOnly)
{
    Lines lines;
    lines.send(COMMANDS);
    lines.end();
    lines.request.ask(2);
    for (int beat = 0; beat < 5; ++beat)
    {
        lines.beat();
        lines.end();
    }
    ASSERT_EQ(lines.left.size(), 6U);
    EXPECT_EQ(lines.asked(1), Outputs{2});
    for (std::size_t i = 2; i < lines.left.size(); ++i)
    {
        EXPECT_EQ(lines.left.at(i), burstFor(COMMANDS)) << "frame " << i;
    }
}

TEST(DshotRequestTest, AsksWithTheStops)
{
    Lines lines;
    lines.request.ask(2);
    for (int beat = 0; beat < 5; ++beat)
    {
        lines.beat();
        lines.end();
    }
    ASSERT_EQ(lines.left.size(), 5U);
    EXPECT_EQ(lines.asked(0), Outputs{2});
    EXPECT_EQ(lines.left.at(0), askingBurstFor(EscCommands{}, 2)); // the value stays 0
    for (std::size_t i = 1; i < lines.left.size(); ++i)
    {
        EXPECT_EQ(lines.left.at(i), burstFor(EscCommands{})) << "frame " << i;
    }
}

TEST(DshotRequestTest, AsksWithANewCommand)
{
    Lines lines;
    lines.request.ask(0);
    lines.send(COMMANDS);
    ASSERT_EQ(lines.left.size(), 1U);
    EXPECT_EQ(lines.asked(0), Outputs{0});
    EXPECT_EQ(lines.left.at(0), askingBurstFor(COMMANDS, 0));
}

TEST(DshotRequestTest, AsksInTheFrameThatFollowsTheOneThatRuns)
{
    Lines lines;
    lines.send(COMMANDS);
    lines.request.ask(1);
    EXPECT_EQ(lines.asked(lines.left.size() - 1), Outputs{});
    lines.end();
    lines.beat();
    EXPECT_EQ(lines.asked(lines.left.size() - 1), Outputs{1});
}

TEST(DshotRequestTest, ACommandWrittenDuringTheFrameThatAsksIsWhole)
{
    Lines lines;
    lines.request.ask(3);
    lines.send(COMMANDS);
    lines.send(OTHER_COMMANDS);
    ASSERT_EQ(lines.left.size(), 1U); // the second command waits
    EXPECT_EQ(lines.asked(0), Outputs{3});
    lines.end();
    ASSERT_EQ(lines.left.size(), 2U);
    EXPECT_EQ(lines.left.back(), burstFor(OTHER_COMMANDS));
}

TEST(DshotRequestTest, ALateFrameThatAskedIsPutBack)
{
    Lines lines;
    lines.request.ask(0);
    lines.beat();
    lines.beat();
    ASSERT_EQ(lines.left.size(), 2U);
    EXPECT_EQ(lines.asked(0), Outputs{0});
    EXPECT_EQ(lines.left.at(1), burstFor(EscCommands{}));
}

TEST(DshotRequestTest, TheLastRequestTakesThePlaceOfTheOneThatWaits)
{
    Lines lines;
    lines.request.ask(0);
    lines.request.ask(3);
    for (int beat = 0; beat < 3; ++beat)
    {
        lines.beat();
        lines.end();
    }
    ASSERT_EQ(lines.left.size(), 3U);
    EXPECT_EQ(lines.asked(0), Outputs{3});
    EXPECT_EQ(lines.asked(1), Outputs{});
    EXPECT_EQ(lines.asked(2), Outputs{});
}

TEST(DshotRequestTest, ARequestDoesNotHoldTheCommand)
{
    Lines lines;
    lines.send(COMMANDS);
    lines.end();
    for (std::uint32_t beat = 0; beat < DshotPacer::HOLD_BEATS; ++beat)
    {
        lines.request.ask(0);
        lines.beat();
        lines.end();
    }
    EXPECT_EQ(lines.left.back(), askingBurstFor(EscCommands{}, 0));
    EXPECT_EQ(lines.pacer.silences(), 1U);
}

// NOLINTBEGIN(readability-function-cognitive-complexity): only from EXPECT_DEATH
TEST(DshotRequestDeathTest, AnOutputThatIsNotThereStopsTheProgram)
{
    DshotRequest request;
    EXPECT_DEATH(request.ask(ESC_OUTPUTS), "output < ESC_OUTPUTS");
}
// NOLINTEND(readability-function-cognitive-complexity)

// NOLINTEND(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers)

} // namespace quadrille::esc
