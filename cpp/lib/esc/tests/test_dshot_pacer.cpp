#include "esc/services/dshot_pacer.hpp"

#include <gtest/gtest.h>

#include <cstdint>

namespace quadrille::esc
{

namespace
{

    using Frame = DshotPacer::Frame;

    /** The beats of a command before the stops take its place */
    constexpr std::uint32_t HELD_BEATS{DshotPacer::HOLD_BEATS - 1};

    /** Enough beats with no command to pass the hold */
    constexpr std::uint32_t IDLE_BEATS{200};

    /** The beats watched once the stops have taken the place of a command */
    constexpr std::uint32_t STOPPED_BEATS{100};

    /** The beats of a command before a new one, within its hold */
    constexpr std::uint32_t BEATS_BEFORE_THE_NEXT{100};

    /** A pacer whose command has been sent and has ended, and that command */
    Frame sendOne(DshotPacer &pacer)
    {
        const Frame slot = pacer.beginWrite();
        EXPECT_EQ(pacer.commit(), slot);
        EXPECT_EQ(pacer.onFrameEnd(), Frame::NONE);
        return slot;
    }

    /** A beat that starts the frame expected, then the end of this frame */
    void expectBeat(DshotPacer &pacer, Frame expected)
    {
        EXPECT_EQ(pacer.onBeat(), expected);
        EXPECT_EQ(pacer.onFrameEnd(), Frame::NONE);
    }

} // namespace

TEST(DshotPacer, StopsBeforeACommand)
{
    DshotPacer pacer;
    for (std::uint32_t beat = 0; beat < IDLE_BEATS; ++beat)
    {
        expectBeat(pacer, Frame::STOPS);
    }
    EXPECT_EQ(pacer.silences(), 0U);
}

TEST(DshotPacer, ANewCommandAtOnce)
{
    DshotPacer pacer;
    const Frame slot = pacer.beginWrite();
    EXPECT_TRUE(slot == Frame::FIRST || slot == Frame::SECOND);
    EXPECT_EQ(pacer.commit(), slot);
}

TEST(DshotPacer, ANewCommandAtTheEnd)
{
    DshotPacer pacer;
    EXPECT_EQ(pacer.onBeat(), Frame::STOPS);
    const Frame slot = pacer.beginWrite();
    EXPECT_EQ(pacer.commit(), Frame::NONE);
    EXPECT_EQ(pacer.onFrameEnd(), slot);
    EXPECT_EQ(pacer.onFrameEnd(), Frame::NONE);
}

TEST(DshotPacer, TheLastOfTwo)
{
    DshotPacer pacer;
    const Frame onTheLines = pacer.beginWrite();
    EXPECT_EQ(pacer.commit(), onTheLines);

    const Frame first = pacer.beginWrite();
    EXPECT_NE(first, onTheLines);
    EXPECT_EQ(pacer.commit(), Frame::NONE);
    const Frame second = pacer.beginWrite();
    EXPECT_NE(second, onTheLines);
    EXPECT_EQ(pacer.commit(), Frame::NONE);

    EXPECT_EQ(pacer.onFrameEnd(), second);
}

TEST(DshotPacer, TheSameAgain)
{
    DshotPacer pacer;
    const Frame command = sendOne(pacer);
    for (std::uint32_t beat = 0; beat < 3; ++beat)
    {
        expectBeat(pacer, command);
    }
}

TEST(DshotPacer, AHalfWrittenOneWaits)
{
    DshotPacer pacer;
    const Frame old = sendOne(pacer);
    const Frame slot = pacer.beginWrite();
    EXPECT_NE(slot, old);
    EXPECT_EQ(pacer.onBeat(), old);
    EXPECT_EQ(pacer.onFrameEnd(), Frame::NONE);
    EXPECT_EQ(pacer.onBeat(), old);
    EXPECT_EQ(pacer.commit(), Frame::NONE);
    EXPECT_EQ(pacer.onFrameEnd(), slot);
}

TEST(DshotPacer, AWaitingOneWrittenAgain)
{
    DshotPacer pacer;
    const Frame onTheLines = pacer.beginWrite();
    EXPECT_EQ(pacer.commit(), onTheLines);
    static_cast<void>(pacer.beginWrite());
    EXPECT_EQ(pacer.commit(), Frame::NONE);

    const Frame slot = pacer.beginWrite();
    EXPECT_NE(slot, onTheLines);
    EXPECT_EQ(pacer.onFrameEnd(), Frame::NONE);
    EXPECT_EQ(pacer.commit(), slot);
}

TEST(DshotPacer, StopsAfterTheHold)
{
    DshotPacer pacer;
    const Frame command = sendOne(pacer);
    for (std::uint32_t beat = 1; beat <= HELD_BEATS; ++beat)
    {
        expectBeat(pacer, command);
    }
    EXPECT_EQ(pacer.silences(), 0U);
    for (std::uint32_t beat = 0; beat <= STOPPED_BEATS; ++beat)
    {
        expectBeat(pacer, Frame::STOPS);
    }
    EXPECT_EQ(pacer.silences(), 1U);
}

TEST(DshotPacer, ANewCommandRestartsTheHold)
{
    DshotPacer pacer;
    const Frame first = sendOne(pacer);
    for (std::uint32_t beat = 1; beat <= BEATS_BEFORE_THE_NEXT; ++beat)
    {
        expectBeat(pacer, first);
    }

    const Frame second = sendOne(pacer);
    EXPECT_NE(second, first);
    for (std::uint32_t beat = 1; beat <= HELD_BEATS; ++beat)
    {
        expectBeat(pacer, second);
    }
    EXPECT_EQ(pacer.silences(), 0U);
    expectBeat(pacer, Frame::STOPS);
    EXPECT_EQ(pacer.silences(), 1U);
}

TEST(DshotPacer, BackAfterASilence)
{
    DshotPacer pacer;
    static_cast<void>(sendOne(pacer));
    for (std::uint32_t beat = 1; beat <= DshotPacer::HOLD_BEATS; ++beat)
    {
        static_cast<void>(pacer.onBeat());
        static_cast<void>(pacer.onFrameEnd());
    }

    const Frame command = sendOne(pacer);
    for (std::uint32_t beat = 1; beat <= HELD_BEATS; ++beat)
    {
        expectBeat(pacer, command);
    }
    EXPECT_EQ(pacer.silences(), 1U);
    expectBeat(pacer, Frame::STOPS);
    EXPECT_EQ(pacer.silences(), 2U);
}

TEST(DshotPacer, ALateFrameIsCounted)
{
    DshotPacer pacer;
    EXPECT_EQ(pacer.onBeat(), Frame::STOPS);
    EXPECT_EQ(pacer.lateFrames(), 0U);
    EXPECT_NE(pacer.onBeat(), Frame::NONE);
    EXPECT_EQ(pacer.lateFrames(), 1U);
}

TEST(DshotPacer, ALateBeatTakesTheCommandThatWaits)
{
    DshotPacer pacer;
    const Frame running = pacer.beginWrite();
    EXPECT_EQ(pacer.commit(), running);
    const Frame waiting = pacer.beginWrite();
    EXPECT_NE(waiting, running);
    EXPECT_EQ(pacer.commit(), Frame::NONE);

    EXPECT_EQ(pacer.onBeat(), waiting);
    EXPECT_EQ(pacer.lateFrames(), 1U);
    EXPECT_EQ(pacer.onFrameEnd(), Frame::NONE); // it waits no more
}

} // namespace quadrille::esc
