#include "block_inbox.hpp"
#include "link_layer_pair.hpp"
#include "memory_link.hpp"
#include "recording_link_layer_listener.hpp"

#include "datalink/constants/datalink_constants.hpp"
#include "datalink/constants/link_timings.hpp"
#include "datalink/models/in_flight_frame.hpp"
#include "datalink/models/link_layer_storage.hpp"
#include "datalink/models/link_timing.hpp"
#include "datalink/models/neighbour_entry.hpp"
#include "datalink/services/abs_link.hpp"
#include "datalink/services/link_layer.hpp"
#include "datalink/types/delivery.hpp"
#include "datalink/types/link_kind.hpp"
#include "datalink/types/neighbour.hpp"
#include "time/types/clocks.hpp"

#include <gtest/gtest.h>

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <random>
#include <span>
#include <vector>

namespace quadrille::datalink
{
namespace
{

    using SysTime = time::TimePoint<time::SystemClock>;
    using Kind = LinkLayerEvent::Kind;
    using std::chrono::milliseconds;
    using std::chrono::seconds;

    constexpr Neighbour A = LinkLayerPair::A_ADDRESS;
    constexpr Neighbour B = LinkLayerPair::B_ADDRESS;
    constexpr Neighbour STRANGER = 0x99;
    /** @brief The time the tests start at: any time, far from 0 */
    constexpr SysTime T0{seconds(100)};
    /** @brief The step of the time in the tests, as the tick of the thread of datalink */
    constexpr milliseconds STEP{10};
    /** @brief The times of LinkLayerPair */
    constexpr LinkTiming TIMING = UDP_TIMING;
    /** @brief A time after the handshake, before anything is due */
    constexpr milliseconds LATER{100};
    /** @brief A long run of the layers, with nothing to send */
    constexpr seconds LONG_RUN{10};
    /** @brief Any start number, for a HELLO made by hand */
    constexpr std::uint32_t ANY_START = 7;

    constexpr auto byteOf(LinkKind kind)
    {
        return static_cast<std::uint8_t>(kind);
    }

    /** @brief A HELLO as a neighbour sends it: [kind][version][start, big-endian] */
    std::vector<std::uint8_t> hello(std::uint8_t version, std::uint32_t start)
    {
        constexpr unsigned BYTE = 8;
        return {byteOf(LinkKind::HELLO),
                version,
                static_cast<std::uint8_t>(start >> (3 * BYTE)),
                static_cast<std::uint8_t>(start >> (2 * BYTE)),
                static_cast<std::uint8_t>(start >> BYTE),
                static_cast<std::uint8_t>(start)};
    }

    /** @brief Runs process() on both layers of the pair at each step after from, up to to */
    void runUntil(LinkLayerPair &pair, SysTime from, SysTime to)
    {
        for (SysTime now = from + STEP; now <= to; now += STEP)
        {
            pair.process(now);
        }
    }

    TEST(LinkLayer, HandshakeBringsBothSidesUp)
    {
        LinkLayerPair pair;

        pair.start(T0);

        EXPECT_TRUE(pair.a().isUp(B));
        EXPECT_TRUE(pair.b().isUp(A));
        ASSERT_EQ(pair.listenerA.kinds(), std::vector<Kind>{Kind::UP});
        EXPECT_EQ(pair.listenerA.events()[0].neighbour, B);
        EXPECT_EQ(pair.listenerA.events()[0].link, LinkLayerPair::A_INDEX);
        EXPECT_EQ(pair.listenerA.events()[0].time, T0);
        ASSERT_EQ(pair.listenerB.kinds(), std::vector<Kind>{Kind::UP});
        EXPECT_EQ(pair.listenerB.events()[0].neighbour, A);
        EXPECT_EQ(pair.listenerB.events()[0].link, LinkLayerPair::B_INDEX);
        EXPECT_EQ(pair.linkA.countSent(LinkKind::HELLO), 1U);
        EXPECT_EQ(pair.linkB.countSent(LinkKind::HELLO_ACK), 1U);
        std::vector<Neighbour> up;
        pair.a().forEachUp([&up](Neighbour neighbour) { up.push_back(neighbour); });
        EXPECT_EQ(up, std::vector<Neighbour>{B});
    }

    TEST(LinkLayer, TheSideWithNoFixedNeighbourSendsNoHello)
    {
        LinkLayerPair pair;
        pair.b().start(pair.listenerB, T0);

        for (SysTime now = T0; now <= T0 + LONG_RUN; now += STEP)
        {
            static_cast<void>(pair.b().process(now));
        }

        EXPECT_EQ(pair.linkB.countSent(LinkKind::HELLO), 0U);
    }

    TEST(LinkLayer, AHelloIsSentAgainEveryHelloPeriodWhileDown)
    {
        LinkLayerPair pair;
        pair.linkA.setDown(true);
        pair.start(T0);
        EXPECT_EQ(pair.linkA.countSent(LinkKind::HELLO), 1U);

        runUntil(pair, T0, T0 + TIMING.helloPeriod - STEP);
        EXPECT_EQ(pair.linkA.countSent(LinkKind::HELLO), 1U);
        runUntil(pair, T0 + TIMING.helloPeriod - STEP, T0 + seconds(1));

        // At 0, 250, 500, 750 and 1000 ms
        EXPECT_EQ(pair.linkA.countSent(LinkKind::HELLO),
                  static_cast<std::size_t>(1 + (seconds(1) / TIMING.helloPeriod)));
        EXPECT_FALSE(pair.a().isUp(B));
    }

    TEST(LinkLayer, AKeepaliveGoesOutAfterKeepaliveAfterWithNothingSent)
    {
        LinkLayerPair pair;
        pair.start(T0);

        runUntil(pair, T0, T0 + TIMING.keepaliveAfter - STEP);
        EXPECT_EQ(pair.linkA.countSent(LinkKind::KEEPALIVE), 0U);
        pair.process(T0 + TIMING.keepaliveAfter);
        EXPECT_EQ(pair.linkA.countSent(LinkKind::KEEPALIVE), 1U);
        runUntil(pair, T0 + TIMING.keepaliveAfter, T0 + (2 * TIMING.keepaliveAfter) - STEP);

        EXPECT_EQ(pair.linkA.countSent(LinkKind::KEEPALIVE), 1U);
        EXPECT_TRUE(pair.a().isUp(B));
        EXPECT_TRUE(pair.b().isUp(A));
    }

    TEST(LinkLayer, AKeepaliveKeepsAnIdleNeighbourUp)
    {
        LinkLayerPair pair;
        pair.start(T0);

        runUntil(pair, T0, T0 + LONG_RUN);

        EXPECT_TRUE(pair.a().isUp(B));
        EXPECT_TRUE(pair.b().isUp(A));
        EXPECT_EQ(pair.listenerA.kinds(), std::vector<Kind>{Kind::UP});
    }

    TEST(LinkLayer, ANeighbourSilentForNeighbourLostAfterGoesDown)
    {
        LinkLayerPair pair;
        pair.start(T0);
        pair.linkA.setDown(true);
        pair.linkB.setDown(true);

        runUntil(pair, T0, T0 + TIMING.neighbourLostAfter - STEP);
        EXPECT_TRUE(pair.a().isUp(B));
        EXPECT_TRUE(pair.b().isUp(A));
        const std::size_t hellos = pair.linkA.countSent(LinkKind::HELLO);
        pair.process(T0 + TIMING.neighbourLostAfter);

        EXPECT_FALSE(pair.a().isUp(B));
        EXPECT_FALSE(pair.b().isUp(A));
        EXPECT_EQ(pair.listenerA.kinds(), (std::vector<Kind>{Kind::UP, Kind::DOWN}));
        EXPECT_EQ(pair.listenerB.kinds(), (std::vector<Kind>{Kind::UP, Kind::DOWN}));
        EXPECT_EQ(pair.linkA.countSent(LinkKind::HELLO), hellos + 1); // the HELLO start again
    }

    TEST(LinkLayer, AHelloOfAnotherVersionLeavesTheNeighbourIncompatible)
    {
        constexpr std::uint8_t OTHER_VERSION = PROTOCOL_VERSION + 1;
        LinkLayerPair pair;
        pair.b().start(pair.listenerB, T0);

        pair.linkB.inject(A, hello(OTHER_VERSION, ANY_START));
        pair.pump(T0);
        pair.linkB.inject(A, hello(OTHER_VERSION, ANY_START));
        pair.pump(T0);
        const std::array<std::uint8_t, 3> data{byteOf(LinkKind::DATA), 1, 0xAB};
        pair.linkB.inject(A, data);
        pair.pump(T0);

        ASSERT_EQ(pair.listenerB.kinds(), std::vector<Kind>{Kind::INCOMPATIBLE});
        EXPECT_EQ(pair.listenerB.events()[0].neighbour, A);
        EXPECT_EQ(pair.listenerB.events()[0].version, OTHER_VERSION);
        EXPECT_FALSE(pair.b().isUp(A));
        EXPECT_EQ(pair.b().counters().incompatible, 1U);
        EXPECT_EQ(pair.linkB.countSent(LinkKind::HELLO_ACK), 2U); // each HELLO answered
        EXPECT_EQ(pair.linkB.countSent(LinkKind::NACK), 0U);      // only HELLO is exchanged
    }

    TEST(LinkLayer, AFrameFromANeighbourNotUpIsAnsweredByANack)
    {
        LinkLayerPair pair;
        pair.b().start(pair.listenerB, T0);
        const std::array<std::uint8_t, 3> data{byteOf(LinkKind::DATA), 1, 0xAB};

        pair.linkB.inject(STRANGER, data);
        pair.pump(T0);

        EXPECT_EQ(pair.linkB.countSent(LinkKind::NACK), 1U);
        EXPECT_TRUE(pair.listenerB.events().empty());
        EXPECT_FALSE(pair.b().isUp(STRANGER));
        std::size_t up = 0;
        pair.b().forEachUp([&up](Neighbour) { ++up; });
        EXPECT_EQ(up, 0U);
    }

    TEST(LinkLayer, ANackPutsTheNeighbourDownAndAHelloGoesOutAtOnce)
    {
        LinkLayerPair pair;
        pair.start(T0);
        const std::size_t hellos = pair.linkA.countSent(LinkKind::HELLO);
        const std::array<std::uint8_t, 2> nack{byteOf(LinkKind::NACK), 0};
        const std::array<std::uint8_t, 1> envelope{1};
        const SysTime now = T0 + LATER;
        pair.linkA.dropNext(1, LinkKind::DATA);
        ASSERT_EQ(pair.a().send(B, Delivery::ACKED, envelope, now), LinkLayer::SendResult::OK);

        pair.linkA.inject(B, nack);
        ASSERT_TRUE(pair.deliverOneToA(now));

        EXPECT_FALSE(pair.a().isUp(B));
        EXPECT_EQ(pair.listenerA.kinds(), (std::vector<Kind>{Kind::UP, Kind::DOWN}));
        EXPECT_EQ(pair.linkA.countSent(LinkKind::HELLO), hellos + 1);
        // The frame in flight fails: counted as refused by the NACK, and as failed.
        EXPECT_EQ(pair.a().counters().refusedNack, 1U);
        EXPECT_EQ(pair.a().counters().failedAfterRetries, 1U);

        pair.pump(now);
        EXPECT_TRUE(pair.a().isUp(B));
        EXPECT_EQ(pair.listenerA.kinds(), (std::vector<Kind>{Kind::UP, Kind::DOWN, Kind::UP}));
    }

    TEST(LinkLayer, NacksWhileDownSendNoHelloBeforeHelloPeriod)
    {
        // A burst of NACK, one per frame that was in flight, must not answer each by a HELLO: each
        // HELLO makes the peer fail its own frames in flight.
        constexpr std::size_t NACKS = MAX_IN_FLIGHT_PER_NEIGHBOUR;
        LinkLayerPair pair;
        pair.start(T0);
        const std::array<std::uint8_t, 2> nack{byteOf(LinkKind::NACK), 0};
        const SysTime now = T0 + LATER;

        // The first NACK puts B down, and greets it at once.
        pair.linkA.inject(B, nack);
        ASSERT_TRUE(pair.deliverOneToA(now));
        ASSERT_FALSE(pair.a().isUp(B));
        const std::size_t hellos = pair.linkA.countSent(LinkKind::HELLO);

        // The others find B down: the HELLO keep their period.
        for (std::size_t i = 1; i < NACKS; ++i)
        {
            pair.linkA.inject(B, nack);
            ASSERT_TRUE(pair.deliverOneToA(now + STEP));
        }
        static_cast<void>(pair.a().process(now + TIMING.helloPeriod - STEP));
        EXPECT_EQ(pair.linkA.countSent(LinkKind::HELLO), hellos);

        static_cast<void>(pair.a().process(now + TIMING.helloPeriod));
        EXPECT_EQ(pair.linkA.countSent(LinkKind::HELLO), hellos + 1);
    }

    TEST(LinkLayer, ARestartIsToldDownThenUp)
    {
        LinkLayerPair pair;
        pair.start(T0);
        pair.listenerA.clear();
        const SysTime restart = T0 + LATER;

        pair.makeB(2);
        pair.b().start(pair.listenerB, restart);
        runUntil(pair, restart, T0 + seconds(1));

        EXPECT_EQ(pair.listenerA.kinds(), (std::vector<Kind>{Kind::DOWN, Kind::UP}));
        EXPECT_TRUE(pair.a().isUp(B));
        EXPECT_TRUE(pair.b().isUp(A));
    }

    TEST(LinkLayer, AHelloWithAnotherStartFromANeighbourUpIsToldDownThenUp)
    {
        LinkLayerPair pair;
        pair.start(T0);
        pair.listenerB.clear();
        const SysTime restart = T0 + LATER;

        pair.makeA(2);
        pair.a().start(pair.listenerA, restart);
        pair.pump(restart);

        ASSERT_EQ(pair.listenerB.kinds(), (std::vector<Kind>{Kind::DOWN, Kind::UP}));
        EXPECT_EQ(pair.listenerB.events()[1].time, restart);
        EXPECT_TRUE(pair.a().isUp(B));
        EXPECT_TRUE(pair.b().isUp(A));
    }

    TEST(LinkLayer, AHelloWithTheSameStartFromANeighbourUpIsNotARestart)
    {
        LinkLayerPair pair;
        pair.start(T0);

        pair.linkB.inject(A, hello(PROTOCOL_VERSION, 1));
        pair.pump(T0 + LATER);

        EXPECT_EQ(pair.listenerB.kinds(), std::vector<Kind>{Kind::UP});
        EXPECT_TRUE(pair.b().isUp(A));
    }

    TEST(LinkLayer, AFastRestartOfTheSideWithNoFixedNeighbourRecovers)
    {
        LinkLayerPair pair;
        pair.start(T0);
        const SysTime restart = T0 + LATER;
        const std::array<std::uint8_t, 2> envelope{1, 2};

        pair.makeB(2);
        pair.b().start(pair.listenerB, restart);
        EXPECT_EQ(pair.a().send(B, Delivery::ACKED, envelope, restart), LinkLayer::SendResult::OK);
        pair.pump(restart);
        SysTime now = restart;
        while (!(pair.a().isUp(B) && pair.b().isUp(A)) && now < restart + 2 * TIMING.helloPeriod)
        {
            now += STEP;
            pair.process(now);
        }

        EXPECT_TRUE(pair.a().isUp(B));
        EXPECT_TRUE(pair.b().isUp(A));
        EXPECT_EQ(pair.linkB.countSent(LinkKind::NACK), 1U);
        EXPECT_EQ(pair.listenerA.kinds(), (std::vector<Kind>{Kind::UP, Kind::DOWN, Kind::UP}));
    }

    /** @brief A second drone, A2, on a link of its own, joined to the link of B */
    struct SecondA
    {
        static constexpr Neighbour ADDRESS = 0x0C;

        explicit SecondA(LinkLayerPair &pair)
        {
            EXPECT_EQ(link.start(inbox), AbsLink::StartResult::OK);
            MemoryLink::Connect(link, pair.linkB);
        }

        MemoryLink link{ADDRESS, B};
        BlockInbox inbox;
        RecordingLinkLayerListener listener;
        std::array<NeighbourEntry, 1> neighbours{};
        std::array<InFlightFrame, 1> inFlight{};
        LinkLayer layer{0,
                        link,
                        UDP_TIMING,
                        3,
                        LinkLayerStorage{.neighbours = neighbours, .inFlight = inFlight}};
    };

    TEST(LinkLayer, AFullNeighbourTableDropsANewHello)
    {
        LinkLayerPair pair;
        pair.makeB(1, 1);
        pair.start(T0);
        SecondA second{pair};
        const SysTime now = T0 + LATER;

        second.layer.start(second.listener, now);
        pair.pump(now);

        EXPECT_EQ(pair.b().counters().neighboursFull, 1U);
        EXPECT_FALSE(pair.b().isUp(SecondA::ADDRESS));
        EXPECT_TRUE(pair.b().isUp(A));
        EXPECT_EQ(pair.linkB.countSent(LinkKind::HELLO_ACK), 1U); // the HELLO of A only
    }

    TEST(LinkLayer, AHelloTakesThePlaceOfANeighbourDownWhenTheTableIsFull)
    {
        LinkLayerPair pair;
        pair.makeB(1, 1);
        pair.start(T0);
        pair.linkA.setDown(true);
        runUntil(pair, T0, T0 + TIMING.neighbourLostAfter);
        ASSERT_FALSE(pair.b().isUp(A));
        SecondA second{pair};
        const SysTime now = T0 + TIMING.neighbourLostAfter + LATER;

        second.layer.start(second.listener, now);
        pair.pump(now);
        while (second.inbox.deliverOne(
            [&second, now](Neighbour from, std::span<const std::uint8_t> block) {
                second.layer.onBlock(from, block, now);
            }))
        {
        }

        EXPECT_EQ(pair.b().counters().neighboursFull, 0U);
        EXPECT_TRUE(pair.b().isUp(SecondA::ADDRESS));
        EXPECT_TRUE(second.layer.isUp(B));
    }

    TEST(LinkLayer, AnEnvelopeReachesTheNeighbourWithItsDelivery)
    {
        LinkLayerPair pair;
        pair.start(T0);
        pair.listenerB.clear();
        const std::vector<std::uint8_t> acked{1, 2, 3};
        const std::vector<std::uint8_t> notAcked{4, 5};
        const SysTime now = T0 + STEP;

        EXPECT_EQ(pair.a().send(B, Delivery::ACKED, acked, now), LinkLayer::SendResult::OK);
        EXPECT_EQ(pair.a().send(B, Delivery::NO_ACK, notAcked, now), LinkLayer::SendResult::OK);
        pair.pump(now);

        ASSERT_EQ(pair.listenerB.kinds(), (std::vector<Kind>{Kind::ENVELOPE, Kind::ENVELOPE}));
        EXPECT_EQ(pair.listenerB.events()[0].neighbour, A);
        EXPECT_EQ(pair.listenerB.events()[0].delivery, Delivery::ACKED);
        EXPECT_EQ(pair.listenerB.events()[0].envelope, acked);
        EXPECT_EQ(pair.listenerB.events()[0].time, now);
        EXPECT_EQ(pair.listenerB.events()[1].delivery, Delivery::NO_ACK);
        EXPECT_EQ(pair.listenerB.events()[1].envelope, notAcked);
        EXPECT_EQ(pair.linkA.countSent(LinkKind::DATA), 1U);
        EXPECT_EQ(pair.linkA.countSent(LinkKind::DATA_NO_ACK), 1U);
    }

    TEST(LinkLayer, SendRefusesANeighbourNotUpAndATooLargeEnvelope)
    {
        LinkLayerPair pair;
        const std::vector<std::uint8_t> largest(LinkLayer::MAX_ENVELOPE_SIZE, 1);
        const std::vector<std::uint8_t> tooLarge(LinkLayer::MAX_ENVELOPE_SIZE + 1, 1);

        EXPECT_FALSE(pair.a().hasRoom(B));
        EXPECT_EQ(pair.a().send(B, Delivery::ACKED, largest, T0), LinkLayer::SendResult::NOT_UP);
        pair.start(T0);

        EXPECT_TRUE(pair.a().hasRoom(B));
        EXPECT_FALSE(pair.a().hasRoom(STRANGER));
        EXPECT_EQ(pair.a().send(B, Delivery::ACKED, tooLarge, T0),
                  LinkLayer::SendResult::TOO_LARGE);
        EXPECT_EQ(pair.a().send(B, Delivery::NO_ACK, tooLarge, T0),
                  LinkLayer::SendResult::TOO_LARGE);
        EXPECT_EQ(pair.a().send(B, Delivery::ACKED, largest, T0), LinkLayer::SendResult::OK);
        EXPECT_EQ(pair.a().send(STRANGER, Delivery::NO_ACK, largest, T0),
                  LinkLayer::SendResult::NOT_UP);
    }

    TEST(LinkLayer, ProcessReturnsTheNextTimeSomethingIsDue)
    {
        LinkLayerPair alone;
        alone.b().start(alone.listenerB, T0);
        EXPECT_EQ(alone.b().process(T0), T0 + LinkLayer::IDLE_WAIT);

        LinkLayerPair unplugged;
        unplugged.linkA.setDown(true);
        unplugged.start(T0);
        EXPECT_EQ(unplugged.a().process(T0), T0 + TIMING.helloPeriod);

        LinkLayerPair up;
        up.start(T0);
        ASSERT_TRUE(up.a().isUp(B));
        EXPECT_EQ(up.a().process(T0), T0 + TIMING.keepaliveAfter);
        EXPECT_EQ(up.b().process(T0), T0 + TIMING.keepaliveAfter);

        // A DATA in flight is due again after ackTimeout, before the KEEPALIVE.
        const std::array<std::uint8_t, 1> envelope{1};
        up.linkA.dropNext(1, LinkKind::DATA);
        ASSERT_EQ(up.a().send(B, Delivery::ACKED, envelope, T0), LinkLayer::SendResult::OK);
        EXPECT_EQ(up.a().process(T0), T0 + TIMING.ackTimeout);
    }

    TEST(LinkLayer, AMalformedBlockIsDroppedAndCounted)
    {
        LinkLayerPair pair;
        pair.b().start(pair.listenerB, T0);
        const std::array<std::uint8_t, 0> empty{};
        const std::array<std::uint8_t, 1> unknownKind{9};
        const std::array<std::uint8_t, 3> shortHello{byteOf(LinkKind::HELLO), PROTOCOL_VERSION, 0};
        const std::array<std::uint8_t, 1> shortAck{byteOf(LinkKind::ACK)};

        pair.linkB.inject(A, empty);
        pair.linkB.inject(A, unknownKind);
        pair.linkB.inject(A, shortHello);
        pair.linkB.inject(A, shortAck);
        pair.pump(T0);

        EXPECT_EQ(pair.b().counters().malformed, 4U);
        EXPECT_EQ(pair.linkB.countSent(LinkKind::NACK), 0U);
        EXPECT_EQ(pair.linkB.countSent(LinkKind::HELLO_ACK), 0U);
        EXPECT_FALSE(pair.b().isUp(A));
    }

    TEST(LinkLayer, BlocksGivenBeforeStartAreDropped)
    {
        LinkLayerPair pair;

        pair.linkB.inject(A, hello(PROTOCOL_VERSION, 1));
        pair.pump(T0);
        static_cast<void>(pair.a().process(T0));

        EXPECT_FALSE(pair.b().isUp(A));
        EXPECT_EQ(pair.linkB.countSent(LinkKind::HELLO_ACK), 0U);
        EXPECT_EQ(pair.linkA.countSent(LinkKind::HELLO), 0U);
    }

    /** @brief An envelope of two bytes that holds a number, big-endian */
    std::vector<std::uint8_t> numbered(std::size_t number)
    {
        constexpr unsigned BYTE = 8;
        return {static_cast<std::uint8_t>(number >> BYTE), static_cast<std::uint8_t>(number)};
    }

    /** @brief The number held by an envelope made by numbered() */
    std::size_t numberOf(const std::vector<std::uint8_t> &envelope)
    {
        constexpr unsigned BYTE = 8;
        return (static_cast<std::size_t>(envelope.at(0)) << BYTE) | envelope.at(1);
    }

    /** @brief How long a DATA lives with no ACK: its first send and its retries */
    constexpr time::Duration FRAME_LIFE = TIMING.ackTimeout * (TIMING.retries + 1);

    /**
     * @brief Sends the envelopes numbered first to first + count - 1 as DATA, all at once
     * @return How many send() took
     */
    std::size_t sendNumbered(
        LinkLayer &layer, Neighbour to, std::size_t first, std::size_t count, SysTime now)
    {
        std::size_t taken = 0;
        for (std::size_t number = first; number < first + count; ++number)
        {
            if (layer.send(to, Delivery::ACKED, numbered(number), now) == LinkLayer::SendResult::OK)
            {
                ++taken;
            }
        }
        return taken;
    }

    /**
     * @brief From A to B, sends one numbered DATA per STEP, from 0 to count - 1, and loses one in
     *        dropEvery; both layers run their process() and are pumped at each step
     * @param now The time before the first step, moved to the time of the last
     * @return How many send() took
     */
    std::size_t sendOnePerStep(LinkLayerPair &pair,
                               std::size_t count,
                               std::size_t dropEvery,
                               SysTime &now)
    {
        std::size_t taken = 0;
        for (std::size_t number = 0; number < count; ++number)
        {
            now += STEP;
            pair.process(now);
            if (number % dropEvery == 0)
            {
                pair.linkA.dropNext(1, LinkKind::DATA);
            }
            taken += sendNumbered(pair.a(), B, number, 1, now);
            pair.pump(now);
        }
        return taken;
    }

    /**
     * @brief From A to B, sends the numbered DATA first to first + count - 1, one at a time, and
     *        pumps after each: each is acknowledged before the next, unless a block is lost
     * @return How many send() took
     */
    std::size_t sendEachAndPump(LinkLayerPair &pair,
                                std::size_t first,
                                std::size_t count,
                                SysTime now)
    {
        std::size_t taken = 0;
        for (std::size_t number = first; number < first + count; ++number)
        {
            taken += sendNumbered(pair.a(), B, number, 1, now);
            pair.pump(now);
        }
        return taken;
    }

    /** @brief The ids the receiver tells apart below the highest: the span of the ids in flight */
    constexpr std::size_t DUPLICATE_WINDOW = 64;

    /**
     * @brief Counts how many times each numbered envelope was given to a listener
     * @return One count per number, from 0 to count - 1; other envelopes are left out
     */
    std::vector<std::size_t> timesDelivered(const RecordingLinkLayerListener &listener,
                                            std::size_t count)
    {
        std::vector<std::size_t> times(count, 0);
        for (const LinkLayerEvent &event : listener.events())
        {
            if (event.kind == Kind::ENVELOPE && numberOf(event.envelope) < count)
            {
                ++times[numberOf(event.envelope)];
            }
        }
        return times;
    }

    TEST(LinkLayer, AnAckedEnvelopeIsDeliveredOnce)
    {
        LinkLayerPair pair;
        pair.start(T0);
        pair.listenerB.clear();
        const std::vector<std::uint8_t> envelope{1, 2, 3};
        const SysTime sent = T0 + STEP;

        ASSERT_EQ(pair.a().send(B, Delivery::ACKED, envelope, sent), LinkLayer::SendResult::OK);
        pair.pump(sent);
        runUntil(pair, sent, T0 + seconds(1));

        ASSERT_EQ(pair.listenerB.kinds(), std::vector<Kind>{Kind::ENVELOPE});
        EXPECT_EQ(pair.listenerB.events()[0].delivery, Delivery::ACKED);
        EXPECT_EQ(pair.listenerB.events()[0].envelope, envelope);
        EXPECT_EQ(pair.linkA.countSent(LinkKind::DATA), 1U);
        EXPECT_EQ(pair.linkB.countSent(LinkKind::ACK), 1U);
        EXPECT_EQ(pair.a().counters().failedAfterRetries, 0U);
        EXPECT_EQ(pair.b().counters().duplicates, 0U);
    }

    TEST(LinkLayer, ALostDataIsSentAgainAfterAckTimeout)
    {
        LinkLayerPair pair;
        pair.start(T0);
        pair.listenerB.clear();
        const SysTime sent = T0 + STEP;
        pair.linkA.dropNext(1, LinkKind::DATA);

        ASSERT_EQ(pair.a().send(B, Delivery::ACKED, numbered(1), sent), LinkLayer::SendResult::OK);
        pair.pump(sent);
        runUntil(pair, sent, sent + TIMING.ackTimeout - STEP);
        EXPECT_TRUE(pair.listenerB.events().empty());
        pair.process(sent + TIMING.ackTimeout);

        ASSERT_EQ(pair.listenerB.kinds(), std::vector<Kind>{Kind::ENVELOPE});
        EXPECT_EQ(pair.listenerB.events()[0].time, sent + TIMING.ackTimeout);
        EXPECT_EQ(pair.listenerB.events()[0].envelope, numbered(1));
        EXPECT_EQ(pair.linkA.countSent(LinkKind::DATA), 2U);
    }

    TEST(LinkLayer, ALostAckGivesADuplicateNotDeliveredTwice)
    {
        LinkLayerPair pair;
        pair.start(T0);
        pair.listenerB.clear();
        const SysTime sent = T0 + STEP;
        pair.linkB.dropNext(1, LinkKind::ACK);

        ASSERT_EQ(pair.a().send(B, Delivery::ACKED, numbered(1), sent), LinkLayer::SendResult::OK);
        pair.pump(sent);
        runUntil(pair, sent, T0 + seconds(1));

        EXPECT_EQ(pair.listenerB.count(Kind::ENVELOPE), 1U);
        EXPECT_EQ(pair.b().counters().duplicates, 1U);
        EXPECT_EQ(pair.linkA.countSent(LinkKind::DATA), 2U);
        EXPECT_EQ(pair.linkB.countSent(LinkKind::ACK), 2U); // the duplicate is acknowledged too
        EXPECT_EQ(pair.a().counters().failedAfterRetries, 0U);
    }

    TEST(LinkLayer, AFrameFailsAfterItsRetries)
    {
        LinkLayerPair pair;
        pair.start(T0);
        pair.linkA.setDown(true); // B unplugged: nothing A sends reaches it
        const SysTime sent = T0 + STEP;

        ASSERT_EQ(pair.a().send(B, Delivery::ACKED, numbered(1), sent), LinkLayer::SendResult::OK);
        runUntil(pair, sent, sent + FRAME_LIFE - STEP);
        EXPECT_EQ(pair.linkA.countSent(LinkKind::DATA), TIMING.retries + 1U);
        EXPECT_EQ(pair.a().counters().failedAfterRetries, 0U);
        pair.process(sent + FRAME_LIFE);
        EXPECT_EQ(pair.a().counters().failedAfterRetries, 1U);
        runUntil(pair, sent + FRAME_LIFE, T0 + seconds(1));

        EXPECT_EQ(pair.linkA.countSent(LinkKind::DATA), TIMING.retries + 1U);
        EXPECT_EQ(pair.a().counters().failedAfterRetries, 1U);
        EXPECT_TRUE(pair.a().isUp(B));
    }

    TEST(LinkLayer, ANoAckEnvelopeLostIsNotSentAgain)
    {
        LinkLayerPair pair;
        pair.start(T0);
        pair.listenerB.clear();
        const SysTime sent = T0 + STEP;
        pair.linkA.dropNext(1, LinkKind::DATA_NO_ACK);

        ASSERT_EQ(pair.a().send(B, Delivery::NO_ACK, numbered(1), sent), LinkLayer::SendResult::OK);
        pair.pump(sent);
        runUntil(pair, sent, T0 + seconds(1));

        EXPECT_EQ(pair.linkA.countSent(LinkKind::DATA_NO_ACK), 1U);
        EXPECT_EQ(pair.listenerB.count(Kind::ENVELOPE), 0U);
    }

    TEST(LinkLayer, AFullWindowRefusesTheFrame)
    {
        LinkLayerPair pair;
        pair.start(T0);
        pair.linkB.setDown(true); // B mute: no ACK comes back
        const SysTime sent = T0 + STEP;

        EXPECT_EQ(sendNumbered(pair.a(), B, 0, MAX_IN_FLIGHT_PER_NEIGHBOUR, sent),
                  MAX_IN_FLIGHT_PER_NEIGHBOUR);
        pair.pump(sent);

        EXPECT_FALSE(pair.a().hasRoom(B));
        EXPECT_TRUE(pair.a().isUp(B));
        EXPECT_EQ(pair.a().send(B, Delivery::ACKED, numbered(MAX_IN_FLIGHT_PER_NEIGHBOUR), sent),
                  LinkLayer::SendResult::WINDOW_FULL);
        EXPECT_EQ(pair.a().counters().refusedWindowFull, 1U);
        EXPECT_EQ(pair.linkA.countSent(LinkKind::DATA), MAX_IN_FLIGHT_PER_NEIGHBOUR);
        // A NO_ACK envelope takes no place in the window.
        EXPECT_EQ(pair.a().send(B, Delivery::NO_ACK, numbered(1), sent), LinkLayer::SendResult::OK);

        runUntil(pair, sent, sent + FRAME_LIFE);
        EXPECT_TRUE(pair.a().hasRoom(B)); // the frames failed: their places are free again
        EXPECT_EQ(pair.a().counters().failedAfterRetries, MAX_IN_FLIGHT_PER_NEIGHBOUR);
    }

    TEST(LinkLayer, OrderIsNotKeptAfterARetry)
    {
        LinkLayerPair pair;
        pair.start(T0);
        pair.listenerB.clear();
        const SysTime sent = T0 + STEP;
        pair.linkA.dropNext(1, LinkKind::DATA);

        ASSERT_EQ(pair.a().send(B, Delivery::ACKED, numbered(1), sent), LinkLayer::SendResult::OK);
        ASSERT_EQ(pair.a().send(B, Delivery::ACKED, numbered(2), sent), LinkLayer::SendResult::OK);
        pair.pump(sent);
        runUntil(pair, sent, T0 + seconds(1));

        ASSERT_EQ(pair.listenerB.kinds(), (std::vector<Kind>{Kind::ENVELOPE, Kind::ENVELOPE}));
        EXPECT_EQ(pair.listenerB.events()[0].envelope, numbered(2));
        EXPECT_EQ(pair.listenerB.events()[1].envelope, numbered(1));
    }

    TEST(LinkLayer, IdsWrapAroundPast255)
    {
        constexpr std::size_t COUNT = 600;
        constexpr std::size_t DROP_EVERY = 10;
        LinkLayerPair pair;
        pair.start(T0);
        pair.listenerB.clear();
        SysTime now = T0;

        ASSERT_EQ(sendOnePerStep(pair, COUNT, DROP_EVERY, now), COUNT);
        runUntil(pair, now, now + seconds(1));

        EXPECT_EQ(pair.listenerB.count(Kind::ENVELOPE), COUNT);
        EXPECT_EQ(timesDelivered(pair.listenerB, COUNT), std::vector<std::size_t>(COUNT, 1));
        EXPECT_EQ(pair.linkA.countSent(LinkKind::DATA), COUNT + (COUNT / DROP_EVERY));
        EXPECT_EQ(pair.a().counters().failedAfterRetries, 0U);
        EXPECT_EQ(pair.b().counters().duplicates, 0U);
    }

    TEST(LinkLayer, ARetryPastManyAcknowledgedDataIsDeliveredOnce)
    {
        constexpr std::size_t COUNT = 100; // more than DUPLICATE_WINDOW after the first
        LinkLayerPair pair;
        pair.start(T0);
        pair.listenerB.clear();
        const SysTime sent = T0 + STEP;
        const SysTime retried = sent + TIMING.ackTimeout;
        pair.linkB.dropNext(1, LinkKind::ACK); // the ACK of the first DATA

        // Before the retry of the first, only the ids less than DUPLICATE_WINDOW past it go.
        const std::size_t taken = sendEachAndPump(pair, 0, COUNT, sent);
        EXPECT_EQ(taken, DUPLICATE_WINDOW);
        EXPECT_EQ(pair.a().counters().refusedWindowFull, COUNT - DUPLICATE_WINDOW);
        runUntil(pair, sent, retried);
        EXPECT_EQ(sendEachAndPump(pair, taken, COUNT - taken, retried), COUNT - taken);
        runUntil(pair, retried, retried + seconds(1));

        EXPECT_EQ(pair.listenerB.count(Kind::ENVELOPE), COUNT);
        EXPECT_EQ(timesDelivered(pair.listenerB, COUNT), std::vector<std::size_t>(COUNT, 1));
        EXPECT_EQ(pair.b().counters().duplicates, 1U);
        EXPECT_EQ(pair.a().counters().failedAfterRetries, 0U);
    }

    TEST(LinkLayer, AStuckFrameStopsTheIdsPastTheDuplicateWindow)
    {
        LinkLayerPair pair;
        pair.start(T0);
        const SysTime sent = T0 + STEP;
        pair.linkA.dropNext(1, LinkKind::DATA); // the first DATA, stuck until its retry

        ASSERT_EQ(sendEachAndPump(pair, 0, DUPLICATE_WINDOW, sent), DUPLICATE_WINDOW);

        EXPECT_FALSE(pair.a().hasRoom(B)); // one DATA in flight only, but the ids are too far
        EXPECT_EQ(pair.a().send(B, Delivery::ACKED, numbered(DUPLICATE_WINDOW), sent),
                  LinkLayer::SendResult::WINDOW_FULL);
        EXPECT_EQ(pair.a().counters().refusedWindowFull, 1U);
        pair.process(sent + TIMING.ackTimeout); // the retry of the stuck one is acknowledged
        EXPECT_TRUE(pair.a().hasRoom(B));
        EXPECT_EQ(pair.a().send(B, Delivery::ACKED, numbered(DUPLICATE_WINDOW), sent),
                  LinkLayer::SendResult::OK);
    }

    TEST(LinkLayer, AFrameInFlightFailsWhenItsNeighbourRestarts)
    {
        LinkLayerPair pair;
        pair.start(T0);
        const SysTime sent = T0 + STEP;
        pair.linkA.dropNext(1, LinkKind::DATA);
        ASSERT_EQ(pair.a().send(B, Delivery::ACKED, numbered(1), sent), LinkLayer::SendResult::OK);
        pair.pump(sent);
        const SysTime restart = sent + STEP;

        pair.makeB(2);
        pair.b().start(pair.listenerB, restart);
        runUntil(pair, restart, T0 + seconds(1));

        EXPECT_EQ(pair.listenerB.count(Kind::ENVELOPE), 0U);
        EXPECT_EQ(pair.a().counters().failedAfterRetries, 1U);
        EXPECT_EQ(pair.linkA.countSent(LinkKind::DATA), 2U); // its retry got the NACK
        EXPECT_TRUE(pair.a().isUp(B));
        EXPECT_TRUE(pair.b().isUp(A));
        EXPECT_TRUE(pair.a().hasRoom(B));
    }

    TEST(LinkLayer, ARestartedNeighbourWithNoFixedNeighbourHasItsNewIdsDelivered)
    {
        constexpr std::size_t COUNT = 3;
        LinkLayerPair pair;
        pair.start(T0);
        const SysTime sent = T0 + STEP;
        ASSERT_EQ(sendNumbered(pair.b(), A, 0, COUNT, sent), COUNT);
        pair.pump(sent);
        ASSERT_EQ(pair.listenerA.count(Kind::ENVELOPE), COUNT);
        pair.listenerA.clear();
        const SysTime restart = sent + STEP;

        // B sends no HELLO: A finds the restart by the NACK of its KEEPALIVE, and keeps its entry.
        pair.makeB(2);
        pair.b().start(pair.listenerB, restart);
        runUntil(pair, restart, T0 + seconds(1));
        ASSERT_EQ(pair.listenerA.kinds(), (std::vector<Kind>{Kind::DOWN, Kind::UP}));
        ASSERT_EQ(pair.linkB.countSent(LinkKind::HELLO), 0U);
        const SysTime now = T0 + seconds(1);
        ASSERT_EQ(sendNumbered(pair.b(), A, 0, COUNT, now), COUNT);
        pair.pump(now);

        EXPECT_EQ(pair.listenerA.count(Kind::ENVELOPE), COUNT); // ids 0 to 2 again, all new
        EXPECT_EQ(pair.a().counters().duplicates, 0U);
    }

    TEST(LinkLayer, TheDuplicatesAreForgottenAfterNeighbourLostAfterWithNoData)
    {
        constexpr std::uint8_t ANY_ID = 200;
        LinkLayerPair pair;
        pair.start(T0);
        pair.listenerB.clear();
        const std::array<std::uint8_t, 3> data{byteOf(LinkKind::DATA), ANY_ID, 0xAB};
        const SysTime first = T0 + STEP;
        const SysTime again = first + TIMING.neighbourLostAfter - STEP;
        const SysTime late = again + TIMING.neighbourLostAfter;

        pair.linkB.inject(A, data);
        pair.pump(first);
        runUntil(pair, first, again);
        pair.linkB.inject(A, data);
        pair.pump(again);
        EXPECT_EQ(pair.listenerB.count(Kind::ENVELOPE), 1U);
        EXPECT_EQ(pair.b().counters().duplicates, 1U);
        runUntil(pair, again, late);
        pair.linkB.inject(A, data);
        pair.pump(late);

        EXPECT_TRUE(pair.b().isUp(A)); // kept up by the KEEPALIVE
        EXPECT_EQ(pair.listenerB.count(Kind::ENVELOPE), 2U);
        EXPECT_EQ(pair.b().counters().duplicates, 1U);
    }

    TEST(LinkLayer, AFrameIsNotSentAgainOnceItsDuplicatesCanBeForgotten)
    {
        LinkLayerPair pair;
        pair.start(T0);
        pair.linkA.setDown(true);
        ASSERT_EQ(pair.a().send(B, Delivery::ACKED, numbered(1), T0), LinkLayer::SendResult::OK);

        // A keeps hearing B, and runs process() late, once the frame is as old as the time
        // after which B forgets its duplicates.
        for (SysTime now = T0 + STEP; now < T0 + TIMING.neighbourLostAfter; now += STEP)
        {
            static_cast<void>(pair.b().process(now));
            pair.pump(now);
        }
        static_cast<void>(pair.a().process(T0 + TIMING.neighbourLostAfter));

        EXPECT_TRUE(pair.a().isUp(B));
        EXPECT_EQ(pair.linkA.countSent(LinkKind::DATA), 1U);
        EXPECT_EQ(pair.a().counters().failedAfterRetries, 1U);
    }

    TEST(LinkLayer, RandomBlocksNeverCrash)
    {
        constexpr std::size_t BLOCKS = 10000;
        constexpr std::uint32_t SEED = 1234;
        constexpr int LAST_KIND = 8;        // one past the last kind known
        constexpr std::size_t SHORT = 8;    // half of the blocks are at most this long
        constexpr std::size_t B_EVERY = 10; // B sends a DATA and both process at this period
        constexpr milliseconds BLOCK_STEP{1};
        // NOLINTNEXTLINE(cert-msc32-c,cert-msc51-cpp): a fixed seed, so that a failure comes again
        std::mt19937 random(SEED);
        std::uniform_int_distribution<int> kindOf(0, LAST_KIND);
        std::uniform_int_distribution<int> anyByte(0, std::numeric_limits<std::uint8_t>::max());
        std::uniform_int_distribution<std::size_t> shortSize(0, SHORT);
        std::uniform_int_distribution<std::size_t> anySize(0, BLOCK_SIZE);
        LinkLayerPair pair;
        pair.start(T0);
        SysTime now = T0;
        std::vector<std::uint8_t> block;

        for (std::size_t i = 0; i < BLOCKS; ++i)
        {
            now += BLOCK_STEP;
            block.resize(i % 2 == 0 ? shortSize(random) : anySize(random));
            for (std::uint8_t &byte : block)
            {
                byte = static_cast<std::uint8_t>(anyByte(random));
            }
            if (!block.empty())
            {
                block.front() = static_cast<std::uint8_t>(kindOf(random));
            }
            pair.linkB.inject(A, block);
            if (i % B_EVERY == 0)
            {
                static_cast<void>(pair.b().send(A, Delivery::ACKED, numbered(i), now));
                pair.process(now);
            }
            else
            {
                pair.pump(now);
            }
        }
        runUntil(pair, now, now + LONG_RUN);

        EXPECT_TRUE(pair.a().isUp(B));
        EXPECT_TRUE(pair.b().isUp(A));
    }

    TEST(LinkLayerTiming, TheConstantsAreConsistent)
    {
        EXPECT_TRUE(UART_TIMING.isConsistent());
        EXPECT_TRUE(UDP_TIMING.isConsistent());

        LinkTiming frameOutlivesItsDuplicates = UDP_TIMING;
        frameOutlivesItsDuplicates.neighbourLostAfter =
            UDP_TIMING.ackTimeout * (UDP_TIMING.retries + 1);
        EXPECT_FALSE(frameOutlivesItsDuplicates.isConsistent());
        LinkTiming keepaliveTooLate = UDP_TIMING;
        keepaliveTooLate.keepaliveAfter = UDP_TIMING.neighbourLostAfter;
        EXPECT_FALSE(keepaliveTooLate.isConsistent());
    }

} // namespace
} // namespace quadrille::datalink
