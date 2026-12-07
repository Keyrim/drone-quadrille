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
        const SysTime now = T0 + LATER;

        pair.linkA.inject(B, nack);
        ASSERT_TRUE(pair.deliverOneToA(now));

        EXPECT_FALSE(pair.a().isUp(B));
        EXPECT_EQ(pair.listenerA.kinds(), (std::vector<Kind>{Kind::UP, Kind::DOWN}));
        EXPECT_EQ(pair.linkA.countSent(LinkKind::HELLO), hellos + 1);
        EXPECT_EQ(pair.a().counters().refusedNack, 1U);

        pair.pump(now);
        EXPECT_TRUE(pair.a().isUp(B));
        EXPECT_EQ(pair.listenerA.kinds(), (std::vector<Kind>{Kind::UP, Kind::DOWN, Kind::UP}));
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
