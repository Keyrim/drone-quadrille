#include "fake_uart_port.hpp"

#include "uart/services/abs_uart_listener.hpp"
#include "uart/services/abs_uart_port.hpp"
#include "uart/utilities/ring_read.hpp"

#include <gtest/gtest.h>

#include <array>
#include <cstdint>
#include <vector>

namespace quadrille::uart
{
namespace
{

    class CountingListener final : public AbsUartListener
    {
      public:
        void onReceivedFromInterrupt() override
        {
            ++calls;
        }

        int calls{0};
    };

    std::vector<std::uint8_t> joined(const ring::Pieces &pieces)
    {
        std::vector<std::uint8_t> bytes(pieces.first.begin(), pieces.first.end());
        bytes.insert(bytes.end(), pieces.second.begin(), pieces.second.end());
        return bytes;
    }

    TEST(FakeUartPort, TakeReceivedGivesTheBytesOnceInTwoPiecesWhenTheyWrap)
    {
        std::array<std::uint8_t, 4> ring{};
        FakeUartPort port(ring);
        CountingListener listener;
        ASSERT_EQ(port.start(listener), AbsUartPort::StartResult::OK);

        const std::array<std::uint8_t, 3> before{1, 2, 3};
        port.receive(before);
        EXPECT_EQ(joined(port.takeReceived()), (std::vector<std::uint8_t>{1, 2, 3}));

        const std::array<std::uint8_t, 3> across{4, 5, 6};
        port.receive(across);
        const ring::Pieces pieces = port.takeReceived();
        EXPECT_EQ(pieces.first.size(), 1U);
        EXPECT_EQ(pieces.second.size(), 2U);
        EXPECT_EQ(joined(pieces), (std::vector<std::uint8_t>{4, 5, 6}));

        EXPECT_TRUE(joined(port.takeReceived()).empty());
    }

    TEST(FakeUartPort, SignalCallsTheListenerOnceStartedAndNoMoreOnceStopped)
    {
        std::array<std::uint8_t, 4> ring{};
        FakeUartPort port(ring);
        CountingListener listener;

        port.signal();
        EXPECT_EQ(listener.calls, 0);

        ASSERT_EQ(port.start(listener), AbsUartPort::StartResult::OK);
        port.signal();
        EXPECT_EQ(listener.calls, 1);

        port.stop();
        port.signal();
        EXPECT_EQ(listener.calls, 1);
    }

    TEST(FakeUartPort, StartGivesTheResultTheTestSets)
    {
        std::array<std::uint8_t, 4> ring{};
        FakeUartPort port(ring);
        CountingListener listener;
        port.startResult = AbsUartPort::StartResult::BUSY;

        EXPECT_EQ(port.start(listener), AbsUartPort::StartResult::BUSY);
        port.signal();
        EXPECT_EQ(listener.calls, 0);
    }

    TEST(FakeUartPort, SendFailsUntilStartedThenKeepsTheBytes)
    {
        std::array<std::uint8_t, 4> ring{};
        FakeUartPort port(ring);
        CountingListener listener;
        const std::array<std::uint8_t, 2> bytes{7, 8};

        EXPECT_EQ(port.send(bytes), AbsUartPort::SendResult::FAILED);
        ASSERT_EQ(port.start(listener), AbsUartPort::StartResult::OK);
        EXPECT_EQ(port.send(bytes), AbsUartPort::SendResult::OK);
        EXPECT_EQ(port.sent, (std::vector<std::uint8_t>{7, 8}));
    }

    TEST(FakeUartPort, CountersGiveWhatTheTestSets)
    {
        std::array<std::uint8_t, 4> ring{};
        FakeUartPort port(ring);
        constexpr std::uint32_t OVERRUNS = 2;
        constexpr std::uint32_t LINE_ERRORS = 5;
        port.counts.overruns = OVERRUNS;
        constexpr std::uint32_t LAPS = 3;
        port.counts.lineErrors = LINE_ERRORS;
        port.counts.laps = LAPS;

        EXPECT_EQ(port.counters().overruns, OVERRUNS);
        EXPECT_EQ(port.counters().lineErrors, LINE_ERRORS);
        EXPECT_EQ(port.counters().laps, LAPS);
    }

} // namespace
} // namespace quadrille::uart
