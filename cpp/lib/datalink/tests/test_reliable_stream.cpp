#include "datalink/constants/datalink_constants.hpp"
#include "datalink/models/reliable_record_slot.hpp"
#include "datalink/models/reliable_record_view.hpp"
#include "datalink/services/reliable_stream.hpp"
#include "datalink/types/node_id.hpp"
#include "time/types/clocks.hpp"

#include <gtest/gtest.h>

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <numeric>
#include <optional>
#include <vector>

namespace quadrille::datalink
{
namespace
{

    using std::chrono_literals::operator""ms;
    using Now = time::TimePoint<time::SystemClock>;

    constexpr std::uint32_t MESSAGE_ID = FIRST_TEST_MESSAGE_ID;
    constexpr std::uint32_t OWN_START = 7;
    constexpr std::size_t SLOTS = 128;
    constexpr std::size_t BACKLOG = 100;
    constexpr std::size_t ROOM_PER_TURN = 5;
    constexpr std::size_t NO_LIMIT = std::numeric_limits<std::size_t>::max();

    const Now T0{std::chrono::seconds(5)};

    /** @brief The bit of the bitmap of an ack that covers a number */
    constexpr std::uint64_t bitOf(std::uint32_t upTo, std::uint32_t number)
    {
        return std::uint64_t{1} << (number - upTo - 1);
    }

    /** @brief A record given to trySend, copied */
    struct Tried
    {
        std::uint32_t senderStart{};
        std::uint32_t number{};
        std::uint32_t oldestHeld{};
        std::uint32_t messageId{};
        std::vector<std::uint8_t> payload;
    };

    /** @brief The sender under test and what it was given */
    struct Sender
    {
        Sender()
        {
            stream.bind(MESSAGE_ID, OWN_START, slots);
            stream.open(std::nullopt, 1);
        }

        /** @brief Pushes records numbered from the next one, each with its number as payload */
        void pushRecords(std::size_t count)
        {
            for (std::size_t i = 0; i < count; ++i)
            {
                const std::array<std::uint8_t, 1> payload{static_cast<std::uint8_t>(pushed + 1)};
                ASSERT_EQ(stream.push(payload), ReliableStream::PushResult::OK);
                ++pushed;
            }
        }

        /**
         * @brief Runs one turn of the stream
         * @return The numbers trySend took; the records it refused are not in it
         */
        std::vector<std::uint32_t> turn(Now now, std::size_t room = NO_LIMIT, bool heard = true)
        {
            std::vector<std::uint32_t> sent;
            stream.process(now, heard, [&](const ReliableRecordView &record) {
                ++triedCount;
                if (sent.size() >= room)
                {
                    return false;
                }
                tried.push_back(Tried{
                    .senderStart = record.senderStart,
                    .number = record.number,
                    .oldestHeld = record.oldestHeld,
                    .messageId = record.messageId,
                    .payload = {record.payload.begin(), record.payload.end()},
                });
                sent.push_back(record.number);
                return true;
            });
            return sent;
        }

        std::array<ReliableRecordSlot, SLOTS> slots{};
        ReliableStream stream;
        std::size_t pushed{0};
        std::size_t triedCount{0};
        std::vector<Tried> tried;
    };

    TEST(ReliableStream, NothingIsSentWhileTheBackendIsNotHeard)
    {
        Sender rig;
        rig.pushRecords(3);

        EXPECT_TRUE(rig.turn(T0, NO_LIMIT, false).empty());
        EXPECT_EQ(rig.triedCount, 0U);

        EXPECT_EQ(rig.turn(T0 + 10ms), (std::vector<std::uint32_t>{1, 2, 3}));
    }

    TEST(ReliableStream, HeldCountsTheRecordsUntilAcknowledged)
    {
        Sender rig;
        rig.pushRecords(3);

        EXPECT_EQ(rig.stream.held(), 3U);

        rig.stream.onAck(OWN_START, 2, 0);
        EXPECT_EQ(rig.stream.held(), 1U);

        EXPECT_EQ(rig.stream.close(), 1U);
        EXPECT_EQ(rig.stream.held(), 0U);
    }

    TEST(ReliableStream, SendsEachRecordOnceThenWaits)
    {
        Sender rig;
        rig.pushRecords(3);

        EXPECT_EQ(rig.turn(T0), (std::vector<std::uint32_t>{1, 2, 3}));
        EXPECT_TRUE(rig.turn(T0 + 10ms).empty());
        EXPECT_TRUE(rig.turn(T0 + RELIABLE_RETRY - 1ms).empty());

        ASSERT_EQ(rig.tried.size(), 3U);
        const Tried &first = rig.tried.front();
        EXPECT_EQ(first.senderStart, OWN_START);
        EXPECT_EQ(first.number, 1U);
        EXPECT_EQ(first.oldestHeld, 1U);
        EXPECT_EQ(first.messageId, MESSAGE_ID);
        EXPECT_EQ(first.payload, (std::vector<std::uint8_t>{1}));
        EXPECT_EQ(rig.stream.messageId(), MESSAGE_ID);
    }

    TEST(ReliableStream, ABacklogDrainsAtThePaceOfTheRoom)
    {
        Sender rig;
        rig.pushRecords(BACKLOG);
        std::vector<std::uint32_t> all;
        Now now = T0;

        for (std::size_t round = 0; round < BACKLOG / ROOM_PER_TURN; ++round)
        {
            const std::vector<std::uint32_t> sent = rig.turn(now, ROOM_PER_TURN);
            ASSERT_EQ(sent.size(), ROOM_PER_TURN);
            all.insert(all.end(), sent.begin(), sent.end());
            // Acknowledged as they go, so that the window moves past the records taken.
            rig.stream.onAck(OWN_START, sent.back(), 0);
            now += 10ms;
        }

        std::vector<std::uint32_t> inOrder(BACKLOG);
        std::iota(inOrder.begin(), inOrder.end(), 1U);
        EXPECT_EQ(all, inOrder);
        EXPECT_TRUE(rig.turn(now).empty());
        EXPECT_EQ(rig.stream.counters().refusedFull, 0U);
    }

    TEST(ReliableStream, NoRecordIsSentPastTheWindowOfTheOldestHeld)
    {
        Sender rig;
        constexpr std::uint32_t ACKED = 10;
        rig.pushRecords(BACKLOG);

        const std::vector<std::uint32_t> first = rig.turn(T0);
        ASSERT_EQ(first.size(), RELIABLE_WINDOW);
        EXPECT_EQ(first.front(), 1U);
        EXPECT_EQ(first.back(), RELIABLE_WINDOW);
        EXPECT_EQ(rig.triedCount, RELIABLE_WINDOW);
        EXPECT_TRUE(rig.turn(T0 + 10ms).empty());
        EXPECT_EQ(rig.triedCount, RELIABLE_WINDOW);

        // The oldest ACKED taken: the window moves by as many.
        rig.stream.onAck(OWN_START, ACKED, 0);
        const std::vector<std::uint32_t> next = rig.turn(T0 + 20ms);
        std::vector<std::uint32_t> expected(ACKED);
        std::iota(expected.begin(), expected.end(), RELIABLE_WINDOW + 1);
        EXPECT_EQ(next, expected);
        EXPECT_EQ(rig.triedCount, RELIABLE_WINDOW + ACKED);
        EXPECT_EQ(rig.stream.counters().refusedFull, 0U);
    }

    TEST(ReliableStream, ARecordNotAckedIsSentAgainAloneAfterReliableRetry)
    {
        Sender rig;
        constexpr std::uint32_t RECORDS = 5;
        rig.pushRecords(RECORDS);
        ASSERT_EQ(rig.turn(T0).size(), RECORDS);

        rig.stream.onAck(OWN_START, 1, bitOf(1, 3) | bitOf(1, 4) | bitOf(1, RECORDS));

        EXPECT_TRUE(rig.turn(T0 + RELIABLE_RETRY - 1ms).empty());
        EXPECT_EQ(rig.turn(T0 + RELIABLE_RETRY), (std::vector<std::uint32_t>{2}));
        EXPECT_TRUE(rig.turn(T0 + RELIABLE_RETRY + 10ms).empty());
    }

    TEST(ReliableStream, TheAckFreesEveryRecordItCovers)
    {
        Sender rig;
        constexpr std::uint32_t RECORDS = 8;
        constexpr std::uint32_t UP_TO = 3;
        constexpr std::uint32_t FIFTH = 5;
        constexpr std::uint32_t SIXTH = 6;
        rig.pushRecords(RECORDS);
        ASSERT_EQ(rig.turn(T0).size(), RECORDS);

        rig.stream.onAck(OWN_START, UP_TO, bitOf(UP_TO, FIFTH) | bitOf(UP_TO, SIXTH));

        EXPECT_EQ(rig.turn(T0 + RELIABLE_RETRY), (std::vector<std::uint32_t>{4, 7, 8}));
    }

    TEST(ReliableStream, AnAckOfAnotherStartFreesNothing)
    {
        Sender rig;
        rig.pushRecords(3);
        ASSERT_EQ(rig.turn(T0).size(), 3U);

        rig.stream.onAck(OWN_START + 1, 3, bitOf(3, 4));

        EXPECT_EQ(rig.turn(T0 + RELIABLE_RETRY), (std::vector<std::uint32_t>{1, 2, 3}));
    }

    TEST(ReliableStream, AFullBufferFailsThePush)
    {
        Sender rig;
        rig.pushRecords(SLOTS);
        const std::array<std::uint8_t, 1> payload{0};

        EXPECT_EQ(rig.stream.push(payload), ReliableStream::PushResult::FULL);

        EXPECT_EQ(rig.stream.counters().refusedFull, 1U);
        rig.stream.onAck(OWN_START, 1, 0);
        EXPECT_EQ(rig.stream.push(payload), ReliableStream::PushResult::OK);
    }

    TEST(ReliableStream, APayloadLargerThanReliablePayloadSizeFailsThePush)
    {
        Sender rig;
        const std::array<std::uint8_t, RELIABLE_PAYLOAD_SIZE + 1> tooLarge{};
        const std::array<std::uint8_t, RELIABLE_PAYLOAD_SIZE> largest{};

        EXPECT_EQ(rig.stream.push(tooLarge), ReliableStream::PushResult::TOO_LARGE);
        EXPECT_EQ(rig.stream.push(largest), ReliableStream::PushResult::OK);

        EXPECT_EQ(rig.turn(T0), (std::vector<std::uint32_t>{1}));
        EXPECT_EQ(rig.tried.front().payload.size(), RELIABLE_PAYLOAD_SIZE);
        EXPECT_EQ(rig.stream.counters().refusedFull, 0U);
    }

    TEST(ReliableStream, EveryRecordIsDueWhenTheBackendAppears)
    {
        Sender rig;
        rig.pushRecords(3);
        ASSERT_EQ(rig.turn(T0).size(), 3U);

        rig.stream.onTargetAppeared();

        EXPECT_EQ(rig.turn(T0 + 10ms), (std::vector<std::uint32_t>{1, 2, 3}));
        EXPECT_TRUE(rig.turn(T0 + 20ms).empty());
    }

    TEST(ReliableStream, OldestHeldIsTheOldestKept)
    {
        Sender rig;
        constexpr std::uint32_t RECORDS = 5;
        constexpr std::uint32_t OLDEST_LEFT = 4;
        rig.pushRecords(RECORDS);
        ASSERT_EQ(rig.turn(T0).size(), RECORDS);
        EXPECT_EQ(rig.tried.back().oldestHeld, 1U);

        rig.stream.onAck(OWN_START, 3, 0);
        rig.pushRecords(1);

        EXPECT_EQ(rig.turn(T0 + 10ms), (std::vector<std::uint32_t>{RECORDS + 1}));
        EXPECT_EQ(rig.tried.back().oldestHeld, OLDEST_LEFT);
    }

    TEST(ReliableStream, OpenNumbersFromTheFirstNumberGiven)
    {
        constexpr std::uint32_t FIRST = 41;
        Sender rig;
        rig.stream.open(std::nullopt, FIRST);
        rig.pushRecords(2);

        EXPECT_EQ(rig.turn(T0), (std::vector<std::uint32_t>{FIRST, FIRST + 1}));
        EXPECT_EQ(rig.tried.front().oldestHeld, FIRST);
        EXPECT_EQ(rig.stream.nextNumber(), FIRST + 2);
    }

    TEST(ReliableStream, RetargetMakesEveryRecordHeldDue)
    {
        constexpr NodeId TARGET{3};
        Sender rig;
        rig.stream.open(std::nullopt, 1);
        rig.pushRecords(3);
        ASSERT_EQ(rig.turn(T0).size(), 3U);
        ASSERT_TRUE(rig.turn(T0 + 10ms).empty());

        rig.stream.retarget(TARGET);

        EXPECT_EQ(rig.stream.target(), std::optional<NodeId>{TARGET});
        EXPECT_EQ(rig.turn(T0 + 20ms), (std::vector<std::uint32_t>{1, 2, 3}));
    }

    TEST(ReliableStream, CloseFreesEveryRecordAndCountsThem)
    {
        Sender rig;
        rig.pushRecords(3);

        EXPECT_EQ(rig.stream.close(), 3U);

        EXPECT_FALSE(rig.stream.isOpen());
        const std::array<std::uint8_t, 1> payload{1};
        EXPECT_EQ(rig.stream.push(payload), ReliableStream::PushResult::FULL);
        EXPECT_TRUE(rig.turn(T0).empty());
    }

    TEST(ReliableStream, ReopenedTheStreamStartsAtTheNumberGiven)
    {
        Sender rig;
        rig.pushRecords(3);
        const std::uint32_t next = rig.stream.nextNumber();
        ASSERT_EQ(rig.stream.close(), 3U);

        rig.stream.open(std::nullopt, next);
        rig.pushRecords(1);

        EXPECT_TRUE(rig.stream.isOpen());
        EXPECT_EQ(rig.turn(T0), (std::vector<std::uint32_t>{next}));
        EXPECT_EQ(rig.tried.back().oldestHeld, next);
    }

} // namespace
} // namespace quadrille::datalink
