#include "fake_uart_port.hpp"
#include "ibus_frames.hpp"
#include "rc/models/rc_channels.hpp"
#include "rc/services/abs_rc_backend.hpp"
#include "rc/services/abs_rc_backend_listener.hpp"
#include "rc/services/ibus_backend.hpp"
#include "uart/services/abs_uart_port.hpp"

#include <gtest/gtest.h>

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace quadrille::rc
{

// NOLINTBEGIN(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers): microseconds and
// bytes of the frames, written as the radio and the iBUS protocol give them

namespace
{

    /** What a backend told */
    class RecordingBackendListener final : public AbsRcBackendListener
    {
      public:
        void onReceivedFromInterrupt() override
        {
            ++interrupts;
        }

        void onFrame(const RcChannels &channels) override
        {
            frames.push_back(channels);
        }

        void onFrameDropped() override
        {
            ++dropped;
        }

        int interrupts{0};
        int dropped{0};
        std::vector<RcChannels> frames;
    };

    RcChannels sampleChannels(std::uint16_t first)
    {
        RcChannels channels{};
        for (std::size_t i = 0; i < channels.size(); ++i)
        {
            channels.at(i) = static_cast<std::uint16_t>(first + i);
        }
        return channels;
    }

    // NOLINTNEXTLINE(readability-identifier-naming): a GoogleTest fixture is abstract until TEST_F
    class IbusBackendTest : public ::testing::Test
    {
      protected:
        std::array<std::uint8_t, IbusBackend::RECEIVE_RING_SIZE> m_ring{};
        uart::FakeUartPort m_port{m_ring};
        IbusBackend m_backend{m_port};
        RecordingBackendListener m_listener;
    };

} // namespace

TEST_F(IbusBackendTest, StartStartsThePort)
{
    EXPECT_EQ(m_backend.start(m_listener), AbsRcBackend::StartResult::OK);
    m_port.signal();
    EXPECT_EQ(m_listener.interrupts, 1); // only a started port signals
}

TEST_F(IbusBackendTest, APortThatDoesNotStartIsNoLine)
{
    m_port.startResult = uart::AbsUartPort::StartResult::BUSY;
    EXPECT_EQ(m_backend.start(m_listener), AbsRcBackend::StartResult::NO_LINE);
}

TEST_F(IbusBackendTest, TheInterruptOfThePortReachesTheListener)
{
    ASSERT_EQ(m_backend.start(m_listener), AbsRcBackend::StartResult::OK);
    m_port.signal();
    m_port.signal();
    EXPECT_EQ(m_listener.interrupts, 2);
}

TEST_F(IbusBackendTest, TakeGivesEachValidFrame)
{
    ASSERT_EQ(m_backend.start(m_listener), AbsRcBackend::StartResult::OK);
    m_port.receive(tests::frameOf(sampleChannels(1000)));
    m_port.receive(tests::frameOf(sampleChannels(1100)));
    m_backend.take();
    ASSERT_EQ(m_listener.frames.size(), 2U);
    EXPECT_EQ(m_listener.frames.at(0), sampleChannels(1000));
    EXPECT_EQ(m_listener.frames.at(1), sampleChannels(1100));
    EXPECT_EQ(m_backend.counters().validFrames, 2U);
    EXPECT_EQ(m_listener.dropped, 0);
}

TEST_F(IbusBackendTest, AFrameAcrossTheEndOfTheRingIsFound)
{
    ASSERT_EQ(m_backend.start(m_listener), AbsRcBackend::StartResult::OK);
    // 120 bytes taken: 3 frames, then 24 bytes of noise; the next frame starts at 120
    for (std::uint16_t i = 0; i < 3; ++i)
    {
        m_port.receive(tests::frameOf(sampleChannels(1000 + i)));
    }
    const std::array<std::uint8_t, 24> noise{};
    m_port.receive(noise);
    m_backend.take();
    ASSERT_EQ(m_listener.frames.size(), 3U);
    // the next frame is written across the end of the ring: 8 bytes, then 24 at its start
    m_port.receive(tests::frameOf(sampleChannels(1500)));
    m_backend.take();
    ASSERT_EQ(m_listener.frames.size(), 4U);
    EXPECT_EQ(m_listener.frames.at(3), sampleChannels(1500));
    EXPECT_EQ(m_listener.dropped, 0);
    EXPECT_EQ(m_backend.counters().skippedBytes, 24U);
}

TEST_F(IbusBackendTest, EachDroppedFrameIsTold)
{
    ASSERT_EQ(m_backend.start(m_listener), AbsRcBackend::StartResult::OK);
    for (std::uint16_t i = 0; i < 3; ++i)
    {
        auto frame = tests::frameOf(sampleChannels(1000 + i));
        frame.at(31) = static_cast<std::uint8_t>(frame.at(31) ^ 0xFF);
        m_port.receive(frame);
    }
    m_backend.take();
    EXPECT_EQ(m_listener.dropped, 3);
    EXPECT_EQ(m_backend.counters().droppedFrames, 3U);
    EXPECT_TRUE(m_listener.frames.empty());
}

TEST_F(IbusBackendTest, CountersAddThoseOfThePort)
{
    m_port.counts.overruns = 4;
    m_port.counts.lineErrors = 5;
    const RcBackendCounters counters = m_backend.counters();
    EXPECT_EQ(counters.overruns, 4U);
    EXPECT_EQ(counters.lineErrors, 5U);
    EXPECT_EQ(counters.validFrames, 0U);
}

// NOLINTEND(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers)

} // namespace quadrille::rc
