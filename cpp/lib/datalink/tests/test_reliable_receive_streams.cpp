#include "datalink/constants/datalink_constants.hpp"
#include "datalink/models/reliable_receive_state.hpp"
#include "datalink/models/reliable_record_view.hpp"
#include "datalink/services/reliable_receive_streams.hpp"
#include "datalink/types/node_id.hpp"
#include "time/types/clocks.hpp"

#include <gtest/gtest.h>

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace quadrille::datalink
{
namespace
{

    using std::chrono_literals::operator""ms;
    using Accept = ReliableReceiveStreams::Accept;
    using Now = time::TimePoint<time::SystemClock>;

    constexpr NodeId DRONE = 11;
    constexpr NodeId OTHER_DRONE = 12;
    constexpr std::uint32_t MESSAGE_ID = FIRST_TEST_MESSAGE_ID;
    constexpr std::uint32_t START = 7;
    constexpr std::uint32_t NEW_START = 9;
    constexpr std::size_t STATES = 2;

    const Now T0{std::chrono::seconds(5)};
    const std::array<std::uint8_t, 1> PAYLOAD{1};

    /** @brief The bit of the bitmap of an ack that covers a number */
    constexpr std::uint64_t bitOf(std::uint32_t upTo, std::uint32_t number)
    {
        return std::uint64_t{1} << (number - upTo - 1);
    }

    /** @brief A record of the test type, from a sender that holds every record from 1 */
    ReliableRecordView record(std::uint32_t number,
                              std::uint32_t oldestHeld = 1,
                              std::uint32_t senderStart = START,
                              std::uint32_t messageId = MESSAGE_ID)
    {
        return ReliableRecordView{
            .senderStart = senderStart,
            .number = number,
            .oldestHeld = oldestHeld,
            .messageId = messageId,
            .payload = PAYLOAD,
        };
    }

    /** @brief An ack given to sendAck */
    struct SentAck
    {
        NodeId source{};
        std::uint32_t senderStart{};
        std::uint32_t messageId{};
        std::uint32_t upTo{};
        std::uint64_t above{};

        bool operator==(const SentAck &) const = default;
    };

    /** @brief The receiver under test and what it was given */
    struct Receiver
    {
        /** @brief Accepts a record from DRONE, and marks it taken when it is to deliver */
        Accept take(const ReliableRecordView &view, Now now = T0)
        {
            const Accept accepted = streams.accept(DRONE, view);
            if (accepted == Accept::DELIVER)
            {
                streams.markTaken(DRONE, view, now);
            }
            return accepted;
        }

        /** @brief Runs one turn of the streams; returns the acks sent */
        std::vector<SentAck> turn(Now now)
        {
            std::vector<SentAck> acks;
            streams.process(now,
                            [&](NodeId source,
                                std::uint32_t senderStart,
                                std::uint32_t messageId,
                                std::uint32_t upTo,
                                std::uint64_t above) {
                                acks.push_back({source, senderStart, messageId, upTo, above});
                            });
            return acks;
        }

        std::array<ReliableReceiveState, STATES> states{};
        ReliableReceiveStreams streams{states};
    };

    TEST(ReliableReceiveStreams, RecordsOutOfOrderAreEachDeliveredOnce)
    {
        Receiver rig;
        EXPECT_EQ(rig.take(record(2)), Accept::DELIVER);
        EXPECT_EQ(rig.take(record(1)), Accept::DELIVER);
        EXPECT_EQ(rig.take(record(2)), Accept::DUPLICATE);
        EXPECT_EQ(rig.take(record(3)), Accept::DELIVER);
        EXPECT_EQ(rig.take(record(1)), Accept::DUPLICATE);
    }

    TEST(ReliableReceiveStreams, ARecordFurtherThanTheWindowIsTooFar)
    {
        Receiver rig;
        constexpr std::uint32_t TOO_FAR = RELIABLE_WINDOW + 2;
        constexpr std::uint32_t JUST_PAST = RELIABLE_WINDOW + 1;
        constexpr std::uint32_t LAST_IN = RELIABLE_WINDOW;

        EXPECT_EQ(rig.take(record(TOO_FAR)), Accept::TOO_FAR);
        EXPECT_EQ(rig.streams.counters().droppedTooFar, 1U);
        EXPECT_EQ(rig.take(record(JUST_PAST)), Accept::TOO_FAR);
        EXPECT_EQ(rig.streams.counters().droppedTooFar, 2U);

        EXPECT_EQ(rig.take(record(LAST_IN)), Accept::DELIVER);
        EXPECT_EQ(rig.turn(T0),
                  (std::vector<SentAck>{{DRONE, START, MESSAGE_ID, 0, bitOf(0, LAST_IN)}}));
        EXPECT_EQ(rig.take(record(LAST_IN)), Accept::DUPLICATE);
    }

    TEST(ReliableReceiveStreams, TheAckCarriesUpToAndTheBitmap)
    {
        Receiver rig;
        constexpr std::uint32_t FIFTH = 5;
        for (const std::uint32_t number : {1U, 2U, 4U, FIFTH})
        {
            ASSERT_EQ(rig.take(record(number)), Accept::DELIVER);
        }

        EXPECT_EQ(
            rig.turn(T0),
            (std::vector<SentAck>{{DRONE, START, MESSAGE_ID, 2, bitOf(2, 4) | bitOf(2, FIFTH)}}));
    }

    TEST(ReliableReceiveStreams, AnOldestHeldAheadMovesTheWindowUp)
    {
        // The stream starts at 5 and takes 5, then 11 in its bitmap; the sender then frees 6 to
        // 10, acknowledged by an older stream, so its records carry oldestHeld 11
        constexpr std::uint32_t FIRST = 5;
        constexpr std::uint32_t KEPT_FROM = 11;
        constexpr std::uint32_t LAST_IN = KEPT_FROM + RELIABLE_WINDOW;
        Receiver rig;
        ASSERT_EQ(rig.take(record(FIRST, FIRST)), Accept::DELIVER);
        ASSERT_EQ(rig.take(record(KEPT_FROM, FIRST)), Accept::DELIVER);

        EXPECT_EQ(rig.take(record(LAST_IN, KEPT_FROM)), Accept::DELIVER);
        EXPECT_EQ(rig.take(record(LAST_IN + 1, KEPT_FROM)), Accept::TOO_FAR);
        EXPECT_EQ(rig.take(record(KEPT_FROM, KEPT_FROM)), Accept::DUPLICATE);

        EXPECT_EQ(rig.turn(T0),
                  (std::vector<SentAck>{
                      {DRONE, START, MESSAGE_ID, KEPT_FROM, bitOf(KEPT_FROM, LAST_IN)}}));
    }

    TEST(ReliableReceiveStreams, AnOldestHeldBehindChangesNothing)
    {
        constexpr std::uint32_t FOURTH = 4;
        Receiver rig;
        for (const std::uint32_t number : {1U, 2U, FOURTH})
        {
            ASSERT_EQ(rig.take(record(number)), Accept::DELIVER);
        }

        EXPECT_EQ(rig.streams.accept(DRONE, record(2, 1)), Accept::DUPLICATE);
        EXPECT_EQ(rig.streams.accept(DRONE, record(3, 1)), Accept::DELIVER);

        EXPECT_EQ(rig.turn(T0),
                  (std::vector<SentAck>{{DRONE, START, MESSAGE_ID, 2, bitOf(2, FOURTH)}}));
    }

    TEST(ReliableReceiveStreams, ARecordNotTakenIsNotAcknowledged)
    {
        Receiver rig;
        EXPECT_EQ(rig.streams.accept(DRONE, record(1)), Accept::DELIVER);

        EXPECT_TRUE(rig.turn(T0).empty());
        EXPECT_EQ(rig.streams.accept(DRONE, record(1)), Accept::DELIVER);
    }

    TEST(ReliableReceiveStreams, ANewStartOfTheSenderStartsOver)
    {
        Receiver rig;
        for (const std::uint32_t number : {1U, 2U, 3U})
        {
            ASSERT_EQ(rig.take(record(number)), Accept::DELIVER);
        }

        EXPECT_EQ(rig.take(record(1, 1, NEW_START)), Accept::DELIVER);

        EXPECT_EQ(rig.turn(T0), (std::vector<SentAck>{{DRONE, NEW_START, MESSAGE_ID, 1, 0}}));
        EXPECT_EQ(rig.take(record(2, 1, NEW_START)), Accept::DELIVER);
    }

    TEST(ReliableReceiveStreams, AStateWithNoHistoryStartsAtTheOldestHeld)
    {
        Receiver rig;
        constexpr std::uint32_t OLDEST = 38;
        constexpr std::uint32_t FIRST_SEEN = 40;

        EXPECT_EQ(rig.take(record(FIRST_SEEN, OLDEST)), Accept::DELIVER);
        EXPECT_EQ(rig.take(record(OLDEST, OLDEST)), Accept::DELIVER);
        EXPECT_EQ(rig.take(record(OLDEST - 1, OLDEST)), Accept::DUPLICATE);

        EXPECT_EQ(
            rig.turn(T0),
            (std::vector<SentAck>{{DRONE, START, MESSAGE_ID, OLDEST, bitOf(OLDEST, FIRST_SEEN)}}));
    }

    TEST(ReliableReceiveStreams, AcksAreSentAtMostEveryReliableAckPeriod)
    {
        Receiver rig;
        ASSERT_EQ(rig.take(record(1), T0), Accept::DELIVER);
        EXPECT_EQ(rig.turn(T0), (std::vector<SentAck>{{DRONE, START, MESSAGE_ID, 1, 0}}));

        ASSERT_EQ(rig.take(record(2), T0 + 10ms), Accept::DELIVER);
        EXPECT_TRUE(rig.turn(T0 + 10ms).empty());
        EXPECT_TRUE(rig.turn(T0 + RELIABLE_ACK_PERIOD - 1ms).empty());
        EXPECT_EQ(rig.turn(T0 + RELIABLE_ACK_PERIOD),
                  (std::vector<SentAck>{{DRONE, START, MESSAGE_ID, 2, 0}}));

        EXPECT_TRUE(rig.turn(T0 + (3 * RELIABLE_ACK_PERIOD)).empty());
    }

    TEST(ReliableReceiveStreams, ADuplicateIsAcknowledgedAgain)
    {
        Receiver rig;
        ASSERT_EQ(rig.take(record(1)), Accept::DELIVER);
        ASSERT_EQ(rig.turn(T0).size(), 1U);

        ASSERT_EQ(rig.streams.accept(DRONE, record(1)), Accept::DUPLICATE);
        rig.streams.markDuplicate(DRONE, record(1), T0 + RELIABLE_ACK_PERIOD);

        EXPECT_EQ(rig.turn(T0 + RELIABLE_ACK_PERIOD),
                  (std::vector<SentAck>{{DRONE, START, MESSAGE_ID, 1, 0}}));
    }

    TEST(ReliableReceiveStreams, AStreamWithNoPlaceLeftIsRefused)
    {
        Receiver rig;
        ASSERT_EQ(rig.take(record(1)), Accept::DELIVER);
        ASSERT_EQ(rig.take(record(1, 1, START, MESSAGE_ID + 1)), Accept::DELIVER);

        EXPECT_EQ(rig.streams.accept(OTHER_DRONE, record(1)), Accept::NO_PLACE);
        EXPECT_EQ(rig.streams.counters().receiversFull, 1U);

        rig.streams.forget(DRONE);
        EXPECT_EQ(rig.streams.accept(OTHER_DRONE, record(1)), Accept::DELIVER);
    }

    TEST(ReliableReceiveStreams, AForgottenSenderStartsAtTheOldestHeld)
    {
        Receiver rig;
        constexpr std::uint32_t OLDEST = 3;
        for (const std::uint32_t number : {1U, 2U, 3U})
        {
            ASSERT_EQ(rig.take(record(number)), Accept::DELIVER);
        }

        rig.streams.forget(DRONE);

        EXPECT_TRUE(rig.turn(T0).empty());
        EXPECT_EQ(rig.take(record(OLDEST, OLDEST)), Accept::DELIVER);
    }

} // namespace
} // namespace quadrille::datalink
