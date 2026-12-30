#include "datalink/models/bulk_ack.hpp"
#include "datalink/services/bulk_receive_stream.hpp"

#include <act_os/clock.hpp>

#include <gtest/gtest.h>

#include <cstdint>

namespace quadrille::datalink
{
namespace
{

    using TakeResult = BulkReceiveStream::TakeResult;

    /** A stream opened, to which a test gives the numbers of blocks. */
    class BulkReceiveStreamTest : public ::testing::Test
    {
      protected:
        void SetUp() override
        {
            m_stream.open(1, 2);
        }

        TakeResult take(std::uint32_t sequence, std::uint8_t behind = 0)
        {
            return m_stream.take({.origin = 1, .start = 2, .sequence = sequence, .behind = behind},
                                 act::os::Clock::time_point{});
        }

        BulkReceiveStream m_stream;
    };

    TEST_F(BulkReceiveStreamTest, AcknowledgesWhatCameInOrder)
    {
        EXPECT_EQ(take(0), TakeResult::NEW);
        EXPECT_EQ(take(1), TakeResult::NEW);

        const BulkAck ack = m_stream.ack();
        EXPECT_EQ(ack.origin, 1U);
        EXPECT_EQ(ack.start, 2U);
        EXPECT_EQ(ack.next, 2U);
        EXPECT_EQ(ack.above, 0U);
    }

    TEST_F(BulkReceiveStreamTest, TellsWhatCameAfterAHole)
    {
        (void)take(0);
        EXPECT_EQ(take(2, 1), TakeResult::NEW);
        EXPECT_EQ(take(4, 3), TakeResult::NEW);
        EXPECT_EQ(m_stream.ack().next, 1U);
        EXPECT_EQ(m_stream.ack().above, 0b101U);

        EXPECT_EQ(take(1), TakeResult::NEW);

        EXPECT_EQ(m_stream.ack().next, 3U);
        EXPECT_EQ(m_stream.ack().above, 0b1U);
        EXPECT_EQ(m_stream.takeMissing(), 0U);
    }

    TEST_F(BulkReceiveStreamTest, KnowsABlockThatCameAlready)
    {
        (void)take(0);
        (void)take(2, 1);

        EXPECT_EQ(take(0), TakeResult::DUPLICATE);
        EXPECT_EQ(take(2, 1), TakeResult::DUPLICATE);
    }

    TEST_F(BulkReceiveStreamTest, RecordsNoBlockPastItsWindow)
    {
        // Its sender still holds 0: the last number followed is 63.
        EXPECT_EQ(take(63, 63), TakeResult::NEW);
        EXPECT_EQ(take(64, 64), TakeResult::TOO_FAR);

        EXPECT_EQ(m_stream.ack().next, 0U);
        EXPECT_EQ(m_stream.ack().above, std::uint64_t{1} << 62U);
    }

    TEST_F(BulkReceiveStreamTest, GivesUpWhatItsSenderNoLongerHolds)
    {
        (void)take(0);
        (void)take(2, 1);

        // The sender holds nothing before 5: 1, 3 and 4 never come.
        EXPECT_EQ(take(5), TakeResult::NEW);

        EXPECT_EQ(m_stream.ack().next, 6U);
        EXPECT_EQ(m_stream.takeMissing(), 3U);
        EXPECT_EQ(m_stream.takeMissing(), 0U);
    }

    TEST_F(BulkReceiveStreamTest, GivesUpAHoleLongerThanItsMap)
    {
        (void)take(0);
        (void)take(2, 1);

        EXPECT_EQ(take(1000), TakeResult::NEW);

        EXPECT_EQ(m_stream.ack().next, 1001U);
        EXPECT_EQ(m_stream.takeMissing(), 998U);
    }

    TEST_F(BulkReceiveStreamTest, StartsAtTheOldestBlockItsSenderHolds)
    {
        // A receiver that restarts: the first block it hears is not the first of the stream.
        EXPECT_EQ(take(100, 3), TakeResult::NEW);

        EXPECT_EQ(m_stream.ack().next, 97U);
        EXPECT_EQ(m_stream.ack().above, 0b100U);
        EXPECT_EQ(m_stream.takeMissing(), 0U);
    }

    TEST_F(BulkReceiveStreamTest, GoesRoundTheNumbers)
    {
        EXPECT_EQ(take(0xFFFFFFU), TakeResult::NEW);
        EXPECT_EQ(take(1, 1), TakeResult::NEW);
        EXPECT_EQ(take(0), TakeResult::NEW);

        EXPECT_EQ(m_stream.ack().next, 2U);
    }

} // namespace
} // namespace quadrille::datalink
