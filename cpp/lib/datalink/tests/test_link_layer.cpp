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
#include "datalink/models/round_trips.hpp"
#include "datalink/models/transport_counters.hpp"
#include "datalink/services/abs_link.hpp"
#include "datalink/services/link_layer.hpp"
#include "datalink/types/delivery.hpp"
#include "datalink/types/link_kind.hpp"
#include "datalink/types/neighbour.hpp"

#include <act_os/clock.hpp>

#include <gtest/gtest.h>

#include <algorithm>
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

    using SysTime = act::os::Clock::time_point;
    using Kind = LinkLayerEvent::Kind;
    using std::chrono::milliseconds;
    using std::chrono::seconds;

    constexpr Neighbour A = LinkLayerPair::A_ADDRESS;
    constexpr Neighbour B = LinkLayerPair::B_ADDRESS;
    constexpr Neighbour STRANGER = 0x99;
    /** @brief A second address on the link of B: another node, or A heard by another way */
    constexpr Neighbour SECOND_ADDRESS = 0x0C;
    constexpr std::uint32_t A_START = LinkLayerPair::A_START;
    constexpr std::uint32_t B_START = LinkLayerPair::B_START;
    /** @brief A start number held by neither side of the pair: a node that restarts takes it */
    constexpr std::uint32_t NEW_START = 0x2;
    /** @brief The start number of a node at SECOND_ADDRESS, held by neither side of the pair */
    constexpr std::uint32_t SECOND_START = 0xC1;
    /** @brief A version of the protocol other than this one */
    constexpr std::uint8_t OTHER_VERSION = PROTOCOL_VERSION + 1;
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

    /** @brief A greeting or a beacon as a neighbour sends it: [kind][version][start, big-endian] */
    std::vector<std::uint8_t> greeting(LinkKind kind, std::uint8_t version, std::uint32_t start)
    {
        constexpr unsigned BYTE = 8;
        return {byteOf(kind),
                version,
                static_cast<std::uint8_t>(start >> (3 * BYTE)),
                static_cast<std::uint8_t>(start >> (2 * BYTE)),
                static_cast<std::uint8_t>(start >> BYTE),
                static_cast<std::uint8_t>(start)};
    }

    /** @brief A HELLO as a neighbour sends it */
    std::vector<std::uint8_t> hello(std::uint8_t version, std::uint32_t start)
    {
        return greeting(LinkKind::HELLO, version, start);
    }

    /** @brief A HELLO_ACK as a neighbour sends it */
    std::vector<std::uint8_t> helloAck(std::uint8_t version, std::uint32_t start)
    {
        return greeting(LinkKind::HELLO_ACK, version, start);
    }

    /** @brief A BEACON as a neighbour broadcasts it */
    std::vector<std::uint8_t> beacon(std::uint8_t version, std::uint32_t start)
    {
        return greeting(LinkKind::BEACON, version, start);
    }

    /** @brief Counts the neighbours up of a layer */
    std::size_t countUp(const LinkLayer &layer)
    {
        std::size_t up = 0;
        layer.forEachUp([&up](Neighbour) { ++up; });
        return up;
    }

    /**
     * @brief Sends one envelope to a neighbour once it is up
     * @param sent Whether it was sent before
     * @return Whether it is sent, before or now
     */
    bool sendOnceUp(LinkLayer &layer, Neighbour to, bool sent, SysTime now)
    {
        const std::array<std::uint8_t, 1> envelope{1};
        return sent || (layer.isUp(to) && layer.send(to, Delivery::ACKED, envelope, now) ==
                                              LinkLayer::SendResult::OK);
    }

    /** @brief Whether each side of a pair sent its envelope */
    struct BothSent
    {
        bool a = false; ///< A sent to B
        bool b = false; ///< B sent to A
    };

    /**
     * @brief Gives one block at a time to each side of the pair, until none is left; each side
     *        sends one envelope to the other as soon as it is up, so that a HELLO coming after it
     *        would fail it
     */
    BothSent crossOneAtATime(LinkLayerPair &pair, SysTime now)
    {
        BothSent sent;
        for (std::size_t given = 0; given < LinkLayerPair::PUMP_LIMIT; ++given)
        {
            const bool toA = pair.deliverOneToA(now);
            const bool toB = pair.deliverOneToB(now);
            sent.a = sendOnceUp(pair.a(), B, sent.a, now);
            sent.b = sendOnceUp(pair.b(), A, sent.b, now);
            if (!toA && !toB)
            {
                return sent;
            }
        }
        ADD_FAILURE() << "crossOneAtATime: the layers never stop sending to each other";
        return sent;
    }

    /**
     * @brief Gives B NACKs from A, each delivered before the next is given
     * @return The NACKs delivered
     */
    std::size_t nackB(LinkLayerPair &pair, std::size_t count, SysTime now)
    {
        const std::array<std::uint8_t, 2> nack{byteOf(LinkKind::NACK), 0};
        std::size_t delivered = 0;
        for (std::size_t i = 0; i < count; ++i)
        {
            pair.linkB.inject(A, nack);
            delivered += pair.deliverOneToB(now) ? 1U : 0U;
        }
        return delivered;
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

    TEST(LinkLayer, EachSideBeaconsAtStartThenEveryBeaconPeriod)
    {
        LinkLayerPair up;
        up.start(T0);
        ASSERT_TRUE(up.a().isUp(B));
        // B alone: A is not started, and B never hears it.
        LinkLayerPair alone;
        alone.b().start(alone.listenerB, T0);
        const auto beacons = [&up, &alone] {
            return std::vector<std::size_t>{up.linkA.countSent(LinkKind::BEACON),
                                            up.linkB.countSent(LinkKind::BEACON),
                                            alone.linkB.countSent(LinkKind::BEACON)};
        };
        EXPECT_EQ(beacons(), (std::vector<std::size_t>{1, 1, 1}));

        for (SysTime now = T0 + STEP; now < T0 + TIMING.beaconPeriod; now += STEP)
        {
            up.process(now);
            alone.process(now);
        }
        EXPECT_EQ(beacons(), (std::vector<std::size_t>{1, 1, 1}));
        up.process(T0 + TIMING.beaconPeriod);
        alone.process(T0 + TIMING.beaconPeriod);

        EXPECT_EQ(beacons(), (std::vector<std::size_t>{2, 2, 2}));
        EXPECT_TRUE(up.a().isUp(B));
        EXPECT_FALSE(alone.b().isUp(A));
    }

    TEST(LinkLayer, ABeaconFromANodeNotKnownIsGreeted)
    {
        LinkLayerPair pair;
        pair.b().start(pair.listenerB, T0);
        pair.pump(T0); // the beacon of B is lost: A is not started
        const SysTime now = T0 + LATER;

        pair.a().start(pair.listenerA, now);
        ASSERT_TRUE(pair.deliverOneToB(now)); // the beacon of A
        EXPECT_EQ(pair.linkB.countSent(LinkKind::HELLO), 1U);
        EXPECT_FALSE(pair.b().isUp(A)); // greeted: up once it answers
        pair.pump(now);

        EXPECT_TRUE(pair.a().isUp(B));
        EXPECT_TRUE(pair.b().isUp(A));
        EXPECT_EQ(pair.listenerA.kinds(), std::vector<Kind>{Kind::UP});
        EXPECT_EQ(pair.listenerB.kinds(), std::vector<Kind>{Kind::UP});
        EXPECT_EQ(pair.linkB.countSent(LinkKind::HELLO), 1U);
        EXPECT_EQ(pair.linkA.countSent(LinkKind::HELLO), 0U);
        EXPECT_EQ(pair.linkA.countSent(LinkKind::HELLO_ACK), 1U);
    }

    TEST(LinkLayer, CrossedGreetingsBringBothUpOnce)
    {
        LinkLayerPair pair;
        pair.b().start(pair.listenerB, T0);
        pair.a().start(pair.listenerA, T0); // both beacon before either hears the other

        const BothSent sent = crossOneAtATime(pair, T0);
        runUntil(pair, T0, T0 + LONG_RUN);

        EXPECT_TRUE(sent.a);
        EXPECT_TRUE(sent.b);
        EXPECT_EQ(pair.linkA.countSent(LinkKind::HELLO), 1U);
        EXPECT_EQ(pair.linkB.countSent(LinkKind::HELLO), 1U);
        EXPECT_EQ(pair.listenerA.kinds(), (std::vector<Kind>{Kind::UP, Kind::ENVELOPE}));
        EXPECT_EQ(pair.listenerB.kinds(), (std::vector<Kind>{Kind::UP, Kind::ENVELOPE}));
        EXPECT_EQ(pair.a().counters().failedAfterRetries, 0U);
        EXPECT_EQ(pair.b().counters().failedAfterRetries, 0U);
    }

    TEST(LinkLayer, ABeaconFromANeighbourUpWithTheSameStartChangesNothing)
    {
        LinkLayerPair pair;
        pair.start(T0);
        pair.linkA.setDown(true); // B hears A only by the beacons given below
        const std::size_t hellos = pair.linkB.countSent(LinkKind::HELLO);

        for (SysTime now = T0 + STEP; now < T0 + TIMING.neighbourLostAfter; now += STEP)
        {
            pair.linkB.inject(A, beacon(PROTOCOL_VERSION, A_START));
            pair.process(now);
        }
        EXPECT_TRUE(pair.b().isUp(A));
        EXPECT_EQ(pair.linkB.countSent(LinkKind::HELLO), hellos);
        pair.process(T0 + TIMING.neighbourLostAfter);

        // A beacon refreshes nothing: with only beacons, A is lost as if silent.
        EXPECT_FALSE(pair.b().isUp(A));
        EXPECT_EQ(pair.listenerB.kinds(), (std::vector<Kind>{Kind::UP, Kind::DOWN}));
    }

    TEST(LinkLayer, ItsOwnBeaconIsIgnored)
    {
        LinkLayerPair pair;
        pair.makeB(B_START, 1);
        pair.b().start(pair.listenerB, T0);

        // Its own beacon, come back by another way: it takes no place and is not greeted.
        pair.linkB.inject(STRANGER, beacon(PROTOCOL_VERSION, B_START));
        pair.pump(T0);
        EXPECT_EQ(pair.linkB.countSent(LinkKind::HELLO), 0U);
        pair.linkB.inject(A, beacon(PROTOCOL_VERSION, A_START));
        pair.pump(T0);

        EXPECT_EQ(pair.linkB.countSent(LinkKind::HELLO), 1U); // A, in the one place
        EXPECT_EQ(pair.b().counters().neighboursFull, 0U);
        EXPECT_EQ(pair.b().counters().secondAddress, 0U);
        EXPECT_TRUE(pair.listenerB.events().empty());
    }

    TEST(LinkLayer, ANodeHeardByASecondAddressIsIgnoredOnceUp)
    {
        LinkLayerPair pair;
        pair.start(T0);
        const std::size_t hellos = pair.linkB.countSent(LinkKind::HELLO);
        const std::size_t helloAcks = pair.linkB.countSent(LinkKind::HELLO_ACK);

        pair.linkB.inject(SECOND_ADDRESS, beacon(PROTOCOL_VERSION, A_START));
        pair.linkB.inject(SECOND_ADDRESS, hello(PROTOCOL_VERSION, A_START));
        pair.pump(T0 + LATER);

        EXPECT_EQ(pair.linkB.countSent(LinkKind::HELLO), hellos);
        EXPECT_EQ(pair.linkB.countSent(LinkKind::HELLO_ACK), helloAcks);
        EXPECT_EQ(pair.b().counters().secondAddress, 2U);
        EXPECT_EQ(countUp(pair.b()), 1U);
        EXPECT_TRUE(pair.b().isUp(A));
        EXPECT_EQ(pair.listenerB.kinds(), std::vector<Kind>{Kind::UP});
    }

    TEST(LinkLayer, AGreetingFromASecondAddressMovesAPlaceOnlyGreeted)
    {
        LinkLayerPair pair;
        pair.makeB(B_START, 1);
        pair.b().start(pair.listenerB, T0);
        // A heard by its beacon at a second address: greeted there, where it is not reached.
        pair.linkB.inject(SECOND_ADDRESS, beacon(PROTOCOL_VERSION, A_START));
        pair.pump(T0);
        ASSERT_EQ(pair.linkB.countSent(LinkKind::HELLO), 1U);

        // A answers from its own address, where it is reached.
        pair.linkB.inject(A, helloAck(PROTOCOL_VERSION, A_START));
        pair.pump(T0 + LATER);

        EXPECT_TRUE(pair.b().isUp(A));
        EXPECT_FALSE(pair.b().isUp(SECOND_ADDRESS));
        EXPECT_EQ(countUp(pair.b()), 1U);
        EXPECT_EQ(pair.b().counters().neighboursFull, 0U); // the one place moved
        EXPECT_EQ(pair.b().counters().secondAddress, 0U);
        ASSERT_EQ(pair.listenerB.kinds(), std::vector<Kind>{Kind::UP});
        EXPECT_EQ(pair.listenerB.events()[0].neighbour, A);
    }

    TEST(LinkLayer, ANodeUpAtASecondAddressIsNotTakenAgainAtItsFirst)
    {
        // A up at its address, then lost by silence: its place stays, down, with its start.
        LinkLayerPair pair;
        pair.b().start(pair.listenerB, T0);
        pair.linkB.inject(A, hello(PROTOCOL_VERSION, A_START));
        pair.pump(T0);
        const SysTime lost = T0 + TIMING.neighbourLostAfter;
        static_cast<void>(pair.b().process(lost));
        ASSERT_FALSE(pair.b().isUp(A));
        // A greets from a second address: the place down holds its start, so it comes up there.
        pair.linkB.inject(SECOND_ADDRESS, hello(PROTOCOL_VERSION, A_START));
        pair.pump(lost + STEP);
        ASSERT_TRUE(pair.b().isUp(SECOND_ADDRESS));
        const std::size_t helloAcks = pair.linkB.countSent(LinkKind::HELLO_ACK);

        // Its frames come from its first address again: answered by a NACK, it greets from there.
        const std::array<std::uint8_t, 3> data{byteOf(LinkKind::DATA), 0, 0xAB};
        pair.linkB.inject(A, data);
        pair.linkB.inject(A, hello(PROTOCOL_VERSION, A_START));
        pair.pump(lost + 2 * STEP);

        EXPECT_EQ(pair.linkB.countSent(LinkKind::HELLO_ACK), helloAcks);
        EXPECT_EQ(pair.b().counters().secondAddress, 1U);
        EXPECT_EQ(countUp(pair.b()), 1U);
        EXPECT_TRUE(pair.b().isUp(SECOND_ADDRESS));
        EXPECT_FALSE(pair.b().isUp(A));
    }

    TEST(LinkLayer, AGreetingAtAPlaceOfItsOwnFreesAnotherPlaceOnlyGreetedWithItsStart)
    {
        // A up at its address, then lost by silence: its place stays, down, with its start.
        LinkLayerPair pair;
        pair.makeB(B_START, 2);
        pair.b().start(pair.listenerB, T0);
        pair.linkB.inject(A, hello(PROTOCOL_VERSION, A_START));
        pair.pump(T0);
        const SysTime lost = T0 + TIMING.neighbourLostAfter;
        static_cast<void>(pair.b().process(lost));
        ASSERT_FALSE(pair.b().isUp(A));
        // Its beacon heard at a second address: greeted there, in the second place.
        pair.linkB.inject(SECOND_ADDRESS, beacon(PROTOCOL_VERSION, A_START));
        pair.pump(lost + STEP);
        ASSERT_EQ(pair.linkB.countSent(LinkKind::HELLO), 1U);

        // A answers from its first address, which has its place: the place greeted is freed.
        pair.linkB.inject(A, helloAck(PROTOCOL_VERSION, A_START));
        pair.pump(lost + 2 * STEP);
        ASSERT_TRUE(pair.b().isUp(A));
        EXPECT_EQ(countUp(pair.b()), 1U);
        EXPECT_EQ(pair.listenerB.kinds(), (std::vector<Kind>{Kind::UP, Kind::DOWN, Kind::UP}));

        // The place freed takes the next node: the table of 2 has room.
        constexpr Neighbour THIRD_ADDRESS = 0x0D;
        pair.linkB.inject(THIRD_ADDRESS, beacon(PROTOCOL_VERSION, SECOND_START));
        pair.pump(lost + 3 * STEP);
        EXPECT_EQ(pair.b().counters().neighboursFull, 0U);
        EXPECT_EQ(pair.linkB.countSent(LinkKind::HELLO), 2U);
    }

    TEST(LinkLayer, ABeaconWithTheSameStartFromAPlaceGreetedSendsNoHelloWithinAckTimeout)
    {
        LinkLayerPair pair;
        pair.b().start(pair.listenerB, T0);
        pair.linkB.inject(A, beacon(PROTOCOL_VERSION, A_START));
        pair.pump(T0);
        ASSERT_EQ(pair.linkB.countSent(LinkKind::HELLO), 1U); // A not started: no answer

        pair.linkB.inject(A, beacon(PROTOCOL_VERSION, A_START));
        pair.pump(T0 + TIMING.ackTimeout - STEP);

        EXPECT_EQ(pair.linkB.countSent(LinkKind::HELLO), 1U); // its answer is awaited
    }

    TEST(LinkLayer, ABeaconWithTheSameStartFromAPlaceGreetedGreetsAgainAfterAckTimeout)
    {
        // Its HELLO, or the answer, may be lost: a side greeted sends no NACK, so the beacon of the
        // other side is what greets it again.
        LinkLayerPair pair;
        pair.b().start(pair.listenerB, T0);
        pair.linkB.inject(A, beacon(PROTOCOL_VERSION, A_START));
        pair.pump(T0);
        ASSERT_EQ(pair.linkB.countSent(LinkKind::HELLO), 1U); // A not started: no answer

        pair.linkB.inject(A, beacon(PROTOCOL_VERSION, A_START));
        pair.pump(T0 + TIMING.ackTimeout);

        EXPECT_EQ(pair.linkB.countSent(LinkKind::HELLO), 2U);
        EXPECT_TRUE(pair.listenerB.events().empty()); // never up: nothing to tell
    }

    TEST(LinkLayer, OnAUartOnlyTheBeaconPastAckTimeoutGreetsAPlaceGreetedAgain)
    {
        // On a UART, the beacons come quicker than ackTimeout: those before it are ignored.
        LinkLayerPair pair(UART_TIMING);
        ASSERT_LT(UART_TIMING.beaconPeriod, UART_TIMING.ackTimeout);
        pair.b().start(pair.listenerB, T0);
        pair.linkB.inject(A, beacon(PROTOCOL_VERSION, A_START));
        pair.pump(T0);
        ASSERT_EQ(pair.linkB.countSent(LinkKind::HELLO), 1U); // A not started: no answer

        const SysTime due = T0 + UART_TIMING.ackTimeout;
        for (SysTime now = T0 + UART_TIMING.beaconPeriod; now < due;
             now += UART_TIMING.beaconPeriod)
        {
            pair.linkB.inject(A, beacon(PROTOCOL_VERSION, A_START));
            pair.pump(now);
        }
        EXPECT_EQ(pair.linkB.countSent(LinkKind::HELLO), 1U);

        pair.linkB.inject(A, beacon(PROTOCOL_VERSION, A_START));
        pair.pump(due);
        EXPECT_EQ(pair.linkB.countSent(LinkKind::HELLO), 2U);
    }

    TEST(LinkLayer, ABeaconWithAnotherStartFromAPlaceGreetedGreetsAgain)
    {
        LinkLayerPair pair;
        pair.b().start(pair.listenerB, T0);
        pair.linkB.inject(A, beacon(PROTOCOL_VERSION, A_START));
        pair.pump(T0);
        ASSERT_EQ(pair.linkB.countSent(LinkKind::HELLO), 1U); // A not started: no answer

        pair.linkB.inject(A, beacon(PROTOCOL_VERSION, NEW_START));
        pair.pump(T0 + STEP);

        EXPECT_EQ(pair.linkB.countSent(LinkKind::HELLO), 2U);
        EXPECT_TRUE(pair.listenerB.events().empty()); // never up: nothing to tell
    }

    TEST(LinkLayer, ABeaconWithTheStartOfAPlaceGreetedElsewhereIsASecondAddress)
    {
        LinkLayerPair pair;
        pair.b().start(pair.listenerB, T0);
        pair.linkB.inject(A, beacon(PROTOCOL_VERSION, A_START));
        pair.pump(T0);
        ASSERT_EQ(pair.linkB.countSent(LinkKind::HELLO), 1U); // A not started: no answer

        pair.linkB.inject(SECOND_ADDRESS, beacon(PROTOCOL_VERSION, A_START));
        pair.pump(T0 + STEP);

        EXPECT_EQ(pair.linkB.countSent(LinkKind::HELLO), 1U);
        EXPECT_EQ(pair.b().counters().secondAddress, 1U);
        EXPECT_EQ(pair.b().counters().neighboursFull, 0U);
    }

    TEST(LinkLayer, APlaceGreetedThatNeverAnswersIsFreed)
    {
        LinkLayerPair pair;
        pair.makeB(B_START, 1);
        pair.b().start(pair.listenerB, T0);
        pair.linkB.inject(SECOND_ADDRESS, beacon(PROTOCOL_VERSION, SECOND_START));
        pair.pump(T0);
        ASSERT_EQ(pair.linkB.countSent(LinkKind::HELLO), 1U); // to a node that never answers
        const SysTime held = T0 + TIMING.neighbourLostAfter - STEP;
        for (SysTime now = T0 + STEP; now <= held; now += STEP)
        {
            static_cast<void>(pair.b().process(now));
        }

        // Held until neighbourLostAfter: the next node finds no place.
        pair.linkB.inject(A, beacon(PROTOCOL_VERSION, A_START));
        pair.pump(held);
        EXPECT_EQ(pair.b().counters().neighboursFull, 1U);
        static_cast<void>(pair.b().process(T0 + TIMING.neighbourLostAfter));
        pair.linkB.inject(A, beacon(PROTOCOL_VERSION, A_START));
        pair.pump(T0 + TIMING.neighbourLostAfter);

        EXPECT_EQ(pair.b().counters().neighboursFull, 1U);
        EXPECT_EQ(pair.linkB.countSent(LinkKind::HELLO), 2U); // A, in the place freed
        EXPECT_TRUE(pair.listenerB.events().empty());         // freed with no call: never up
    }

    TEST(LinkLayer, ABeaconOfAnotherVersionLeavesTheNeighbourIncompatible)
    {
        LinkLayerPair pair;
        pair.b().start(pair.listenerB, T0);
        // The second longer, as another version may make it: its version is still read.
        std::vector<std::uint8_t> longer = beacon(OTHER_VERSION, A_START);
        longer.push_back(0);

        pair.linkB.inject(A, beacon(OTHER_VERSION, A_START));
        pair.linkB.inject(A, longer);
        pair.pump(T0);

        ASSERT_EQ(pair.listenerB.kinds(), std::vector<Kind>{Kind::INCOMPATIBLE});
        EXPECT_EQ(pair.listenerB.events()[0].neighbour, A);
        EXPECT_EQ(pair.listenerB.events()[0].version, OTHER_VERSION);
        EXPECT_EQ(pair.b().counters().incompatible, 1U);
        EXPECT_EQ(pair.b().counters().malformed, 0U);
        EXPECT_EQ(pair.linkB.countSent(LinkKind::HELLO), 0U);
        EXPECT_FALSE(pair.b().isUp(A));
    }

    TEST(LinkLayer, ANodeFromBeforeTheBulkLaneIsIncompatible)
    {
        // Version 2 knows no bulk block, and drops the bytes of one as malformed.
        constexpr std::uint8_t BEFORE_THE_BULK_LANE = 2;
        LinkLayerPair pair;
        pair.b().start(pair.listenerB, T0);

        pair.linkB.inject(A, beacon(BEFORE_THE_BULK_LANE, A_START));
        pair.pump(T0);

        EXPECT_EQ(pair.listenerB.kinds(), std::vector<Kind>{Kind::INCOMPATIBLE});
        EXPECT_FALSE(pair.b().isUp(A));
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
        EXPECT_EQ(pair.linkA.countSent(LinkKind::HELLO), hellos); // greeted again at its beacon
    }

    TEST(LinkLayer, AHelloOfAnotherVersionLeavesTheNeighbourIncompatible)
    {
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
        EXPECT_EQ(countUp(pair.b()), 0U);
    }

    TEST(LinkLayer, ANackGreetsTheNeighbourAtOnce)
    {
        // A window of NACK, one per frame that was in flight, gets one HELLO: each HELLO makes the
        // neighbour fail its own frames in flight.
        LinkLayerPair pair;
        pair.start(T0);
        const std::size_t hellos = pair.linkB.countSent(LinkKind::HELLO);
        const std::array<std::uint8_t, 1> envelope{1};
        const SysTime now = T0 + LATER;
        pair.linkB.dropNext(1, LinkKind::DATA);
        ASSERT_EQ(pair.b().send(A, Delivery::ACKED, envelope, now), LinkLayer::SendResult::OK);

        ASSERT_EQ(nackB(pair, MAX_IN_FLIGHT_PER_NEIGHBOUR, now), MAX_IN_FLIGHT_PER_NEIGHBOUR);

        EXPECT_FALSE(pair.b().isUp(A));
        EXPECT_EQ(pair.listenerB.kinds(), (std::vector<Kind>{Kind::UP, Kind::DOWN}));
        EXPECT_EQ(pair.linkB.countSent(LinkKind::HELLO), hellos + 1);
        // The frame in flight fails: counted as refused by the NACK, and as failed.
        EXPECT_EQ(pair.b().counters().refusedNack, 1U);
        EXPECT_EQ(pair.b().counters().failedAfterRetries, 1U);

        pair.pump(now);
        EXPECT_TRUE(pair.b().isUp(A));
        EXPECT_EQ(pair.listenerB.kinds(), (std::vector<Kind>{Kind::UP, Kind::DOWN, Kind::UP}));
    }

    TEST(LinkLayer, ASideGreetedAnswersNoFrameByANack)
    {
        // Its NACK would reach the other side once up again, and put it down: under load both
        // ways, the two sides would go down in turn for as long as they send.
        LinkLayerPair pair;
        pair.start(T0);
        const std::array<std::uint8_t, 1> envelope{1};
        const SysTime now = T0 + LATER;
        pair.linkB.dropNext(1, LinkKind::HELLO);
        ASSERT_EQ(nackB(pair, 1, now), 1U); // a stale NACK of A: B greets A, its HELLO lost
        ASSERT_FALSE(pair.b().isUp(A));

        ASSERT_EQ(pair.a().send(B, Delivery::ACKED, envelope, now), LinkLayer::SendResult::OK);
        pair.pump(now);

        EXPECT_EQ(pair.linkB.countSent(LinkKind::NACK), 0U);
        EXPECT_EQ(pair.listenerB.count(Kind::ENVELOPE), 0U);
        EXPECT_TRUE(pair.a().isUp(B));
    }

    TEST(LinkLayer, AHelloLostIsSentAgainAtTheNextBeaconAfterAckTimeout)
    {
        LinkLayerPair pair;
        pair.start(T0);
        const SysTime now = T0 + LATER;
        const std::size_t hellos = pair.linkB.countSent(LinkKind::HELLO);
        pair.linkB.dropNext(1, LinkKind::HELLO);
        ASSERT_EQ(nackB(pair, 1, now), 1U); // B greets A, its HELLO lost
        ASSERT_LT(LATER + TIMING.ackTimeout, TIMING.beaconPeriod);

        runUntil(pair, now, T0 + TIMING.beaconPeriod); // the next beacon of A

        EXPECT_TRUE(pair.b().isUp(A));
        EXPECT_EQ(pair.linkB.countSent(LinkKind::HELLO), hellos + 2);
        EXPECT_EQ(pair.listenerA.kinds(), (std::vector<Kind>{Kind::UP})); // never down
        EXPECT_EQ(pair.listenerB.kinds(), (std::vector<Kind>{Kind::UP, Kind::DOWN, Kind::UP}));
    }

    TEST(LinkLayer, ARestartIsToldDownThenUp)
    {
        LinkLayerPair pair;
        pair.start(T0);
        pair.listenerA.clear();
        const SysTime restart = T0 + LATER;

        pair.makeB(NEW_START);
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

        pair.linkB.inject(A, hello(PROTOCOL_VERSION, NEW_START));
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

        pair.linkB.inject(A, hello(PROTOCOL_VERSION, A_START));
        pair.pump(T0 + LATER);

        EXPECT_EQ(pair.listenerB.kinds(), std::vector<Kind>{Kind::UP});
        EXPECT_TRUE(pair.b().isUp(A));
    }

    TEST(LinkLayer, AFullNeighbourTableDropsANewHello)
    {
        LinkLayerPair pair;
        pair.makeB(B_START, 1);
        pair.start(T0);

        pair.linkB.inject(SECOND_ADDRESS, hello(PROTOCOL_VERSION, SECOND_START));
        pair.pump(T0 + LATER);

        EXPECT_EQ(pair.b().counters().neighboursFull, 1U);
        EXPECT_FALSE(pair.b().isUp(SECOND_ADDRESS));
        EXPECT_TRUE(pair.b().isUp(A));
        EXPECT_EQ(pair.linkB.countSent(LinkKind::HELLO_ACK), 1U); // the HELLO of A only
    }

    TEST(LinkLayer, AHelloTakesThePlaceOfANeighbourDownWhenTheTableIsFull)
    {
        LinkLayerPair pair;
        pair.makeB(B_START, 1);
        pair.start(T0);
        pair.linkA.setDown(true);
        runUntil(pair, T0, T0 + TIMING.neighbourLostAfter);
        ASSERT_FALSE(pair.b().isUp(A));

        pair.linkB.inject(SECOND_ADDRESS, hello(PROTOCOL_VERSION, SECOND_START));
        pair.pump(T0 + TIMING.neighbourLostAfter + LATER);

        EXPECT_EQ(pair.b().counters().neighboursFull, 0U);
        EXPECT_TRUE(pair.b().isUp(SECOND_ADDRESS));
    }

    /** @brief A second node on a link of its own, joined to the link of B in place of A */
    struct SecondNode
    {
        explicit SecondNode(LinkLayerPair &pair)
        {
            EXPECT_EQ(link.start(inbox), AbsLink::StartResult::OK);
            MemoryLink::Connect(link, pair.linkB);
        }

        /** @brief Gives the blocks queued for B and for this node, in turn, until none is left */
        void pump(LinkLayerPair &pair, SysTime now)
        {
            for (std::size_t given = 0; given < LinkLayerPair::PUMP_LIMIT; ++given)
            {
                const bool toB = pair.deliverOneToB(now);
                const bool toSecond = inbox.deliverOne(
                    [this, now](Neighbour from, std::span<const std::uint8_t> block) {
                        layer.onBlock(from, block, now);
                    });
                if (!toB && !toSecond)
                {
                    return;
                }
            }
            ADD_FAILURE() << "pump: the layers never stop sending to each other";
        }

        /** @brief Runs process() of B and of this node at each step after from, up to to */
        void runUntil(LinkLayerPair &pair, SysTime from, SysTime to)
        {
            for (SysTime now = from + STEP; now <= to; now += STEP)
            {
                static_cast<void>(pair.b().process(now));
                static_cast<void>(layer.process(now));
                pump(pair, now);
            }
        }

        MemoryLink link{SECOND_ADDRESS};
        BlockInbox inbox;
        RecordingLinkLayerListener listener;
        std::array<NeighbourEntry, 1> neighbours{};
        std::array<InFlightFrame, 1> inFlight{};
        LinkLayer layer{0,
                        link,
                        TIMING,
                        MAX_IN_FLIGHT_PER_NEIGHBOUR,
                        SECOND_START,
                        LinkLayerStorage{.neighbours = neighbours, .inFlight = inFlight}};
    };

    TEST(LinkLayer, ARestartOnANewAddressTakesThePlaceOnceTheOldIsLost)
    {
        LinkLayerPair pair;
        pair.makeB(B_START, 1);
        pair.start(T0); // B last hears A at T0
        const SysTime restart = T0 + LATER;
        const SysTime lost = T0 + TIMING.neighbourLostAfter;

        // A starts again at a new address, with a new start: its old address falls silent.
        SecondNode second{pair};
        second.layer.start(second.listener, restart);
        second.pump(pair, restart);
        second.runUntil(pair, restart, lost - STEP);

        EXPECT_TRUE(pair.b().isUp(A));
        EXPECT_FALSE(pair.b().isUp(SECOND_ADDRESS));
        // Each beacon and each greeting of the new address found no place.
        EXPECT_GT(pair.b().counters().neighboursFull, 1U);
        EXPECT_EQ(pair.b().counters().neighboursFull,
                  second.link.countSent(LinkKind::BEACON) + second.link.countSent(LinkKind::HELLO));
        second.runUntil(pair, lost - STEP, lost + TIMING.beaconPeriod);

        EXPECT_FALSE(pair.b().isUp(A));
        EXPECT_TRUE(pair.b().isUp(SECOND_ADDRESS));
        EXPECT_TRUE(second.layer.isUp(B));
        EXPECT_EQ(pair.listenerB.kinds(), (std::vector<Kind>{Kind::UP, Kind::DOWN, Kind::UP}));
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
        // With nothing up, the next beacon, due a beaconPeriod after the last: not now + IDLE_WAIT.
        LinkLayerPair alone;
        alone.b().start(alone.listenerB, T0);
        EXPECT_EQ(alone.b().process(T0), T0 + TIMING.beaconPeriod);
        EXPECT_EQ(alone.b().process(T0 + STEP), T0 + TIMING.beaconPeriod);

        // With beacons rarer than the rest, what else is due shows.
        LinkTiming rareBeacons = TIMING;
        rareBeacons.beaconPeriod = LONG_RUN;
        // A place greeted is freed neighbourLostAfter after its HELLO.
        LinkLayerPair greeted{rareBeacons};
        greeted.b().start(greeted.listenerB, T0);
        greeted.linkB.inject(STRANGER, beacon(PROTOCOL_VERSION, NEW_START));
        greeted.pump(T0);
        EXPECT_EQ(greeted.b().process(T0 + TIMING.neighbourLostAfter - STEP),
                  T0 + TIMING.neighbourLostAfter);

        LinkLayerPair up{rareBeacons};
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
        const std::array<std::uint8_t, 3> shortBeacon{byteOf(LinkKind::BEACON),
                                                      PROTOCOL_VERSION,
                                                      0};
        const std::array<std::uint8_t, 1> shortAck{byteOf(LinkKind::ACK)};

        pair.linkB.inject(A, empty);
        pair.linkB.inject(A, unknownKind);
        pair.linkB.inject(A, shortHello);
        pair.linkB.inject(A, shortBeacon);
        pair.linkB.inject(A, shortAck);
        pair.pump(T0);

        EXPECT_EQ(pair.b().counters().malformed, 5U);
        EXPECT_EQ(pair.linkB.countSent(LinkKind::NACK), 0U);
        EXPECT_EQ(pair.linkB.countSent(LinkKind::HELLO_ACK), 0U);
        EXPECT_EQ(pair.linkB.countSent(LinkKind::HELLO), 0U);
        EXPECT_FALSE(pair.b().isUp(A));
    }

    TEST(LinkLayer, BlocksGivenBeforeStartAreDropped)
    {
        LinkLayerPair pair;

        pair.linkB.inject(A, hello(PROTOCOL_VERSION, A_START));
        pair.pump(T0);
        static_cast<void>(pair.a().process(T0));

        EXPECT_FALSE(pair.b().isUp(A));
        EXPECT_EQ(pair.linkB.countSent(LinkKind::HELLO_ACK), 0U);
        EXPECT_EQ(pair.linkA.countSent(LinkKind::HELLO), 0U);
        EXPECT_EQ(pair.linkA.countSent(LinkKind::BEACON), 0U);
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
    constexpr act::os::Clock::duration FRAME_LIFE = TIMING.ackTimeout * (TIMING.retries + 1);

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

    TEST(LinkLayer, ARoundTripIsMeasuredForADataAcknowledgedAtItsFirstSend)
    {
        LinkLayerPair pair;
        pair.start(T0);
        const SysTime sent = T0 + LATER;

        ASSERT_EQ(pair.a().send(B, Delivery::ACKED, numbered(1), sent), LinkLayer::SendResult::OK);
        ASSERT_TRUE(pair.deliverOneToB(sent + milliseconds(30)));
        ASSERT_TRUE(pair.deliverOneToA(sent + milliseconds(40)));

        const RoundTrips trips = pair.a().counters().roundTrips;
        EXPECT_EQ(trips.count, 1U);
        EXPECT_EQ(trips.total, milliseconds(40));
        EXPECT_EQ(trips.shortest, milliseconds(40));
        EXPECT_EQ(trips.longest, milliseconds(40));
    }

    TEST(LinkLayer, TheShortestAndTheLongestRoundTripsAreKept)
    {
        LinkLayerPair pair;
        pair.start(T0);

        const SysTime first = T0 + LATER;
        ASSERT_EQ(pair.a().send(B, Delivery::ACKED, numbered(1), first), LinkLayer::SendResult::OK);
        ASSERT_TRUE(pair.deliverOneToB(first + milliseconds(10)));
        ASSERT_TRUE(pair.deliverOneToA(first + milliseconds(20)));
        const SysTime second = first + milliseconds(100);
        ASSERT_EQ(pair.a().send(B, Delivery::ACKED, numbered(2), second),
                  LinkLayer::SendResult::OK);
        ASSERT_TRUE(pair.deliverOneToB(second + milliseconds(25)));
        ASSERT_TRUE(pair.deliverOneToA(second + milliseconds(50)));

        const RoundTrips trips = pair.a().counters().roundTrips;
        EXPECT_EQ(trips.count, 2U);
        EXPECT_EQ(trips.total, milliseconds(70));
        EXPECT_EQ(trips.shortest, milliseconds(20));
        EXPECT_EQ(trips.longest, milliseconds(50));
    }

    TEST(LinkLayer, ADataSentAgainIsNotMeasured)
    {
        LinkLayerPair pair;
        pair.start(T0);
        const SysTime sent = T0 + LATER;
        pair.linkA.dropNext(1, LinkKind::DATA);

        ASSERT_EQ(pair.a().send(B, Delivery::ACKED, numbered(1), sent), LinkLayer::SendResult::OK);
        pair.pump(sent);
        pair.process(sent + TIMING.ackTimeout);
        pair.pump(sent + TIMING.ackTimeout);

        EXPECT_EQ(pair.linkA.countSent(LinkKind::DATA), 2U);
        EXPECT_EQ(pair.a().counters().roundTrips.count, 0U);
        EXPECT_EQ(pair.a().counters().roundTrips.shortest, act::os::Clock::duration{});
        EXPECT_EQ(pair.a().counters().roundTrips.longest, act::os::Clock::duration{});
    }

    TEST(LinkLayer, ADataThatFailsIsNotMeasured)
    {
        LinkLayerPair pair;
        pair.start(T0);
        pair.linkA.setDown(true); // B is mute: nothing A sends reaches it
        const SysTime sent = T0 + LATER;

        ASSERT_EQ(pair.a().send(B, Delivery::ACKED, numbered(1), sent), LinkLayer::SendResult::OK);
        runUntil(pair, sent, sent + FRAME_LIFE - STEP);
        pair.process(sent + FRAME_LIFE);

        EXPECT_EQ(pair.a().counters().failedAfterRetries, 1U);
        EXPECT_EQ(pair.a().counters().roundTrips.count, 0U);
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

    TEST(LinkLayer, TheWindowOfTheLinkCapsTheDataInFlight)
    {
        constexpr std::size_t WINDOW = 40;
        LinkLayerPair pair(UDP_TIMING, WINDOW);
        pair.start(T0);
        pair.linkB.setDown(true); // B mute: no ACK comes back
        const SysTime sent = T0 + STEP;

        EXPECT_EQ(sendNumbered(pair.a(), B, 0, WINDOW, sent), WINDOW);
        pair.pump(sent);

        EXPECT_FALSE(pair.a().hasRoom(B));
        EXPECT_EQ(pair.a().send(B, Delivery::ACKED, numbered(WINDOW), sent),
                  LinkLayer::SendResult::WINDOW_FULL);
        EXPECT_EQ(pair.linkA.countSent(LinkKind::DATA), WINDOW);
    }

    TEST(LinkLayer, AWindowOfMaxWindowDeliversEveryEnvelopeOnceAcrossTheWrapOfTheIds)
    {
        constexpr std::size_t COUNT = 300;
        constexpr std::uint32_t ONE_IN = 7;
        constexpr std::uint32_t SEED = 11;
        LinkLayerPair pair(UDP_TIMING, MAX_WINDOW);
        pair.start(T0);
        const std::array<LinkKind, 1> lost{LinkKind::DATA};
        pair.linkA.loseAtRandom(lost, ONE_IN, SEED);

        SysTime now = T0;
        std::size_t next = 0;
        while (next < COUNT)
        {
            now += STEP;
            pair.process(now);
            // Keep the window full.
            while (next < COUNT && pair.a().hasRoom(B))
            {
                EXPECT_EQ(sendNumbered(pair.a(), B, next, 1, now), 1U);
                ++next;
            }
            pair.pump(now);
        }
        runUntil(pair, now, now + FRAME_LIFE + FRAME_LIFE);

        std::vector<std::size_t> delivered;
        for (const LinkLayerEvent &event : pair.listenerB.events())
        {
            if (event.kind == Kind::ENVELOPE)
            {
                delivered.push_back(numberOf(event.envelope));
            }
        }
        std::vector<std::size_t> sorted = delivered;
        std::ranges::sort(sorted);
        EXPECT_EQ(std::ranges::adjacent_find(sorted), sorted.end()) << "a number delivered twice";
        EXPECT_EQ(delivered.size() + pair.a().counters().failedAfterRetries, COUNT);
    }

    TEST(LinkLayer, ABlockTheTransportRefusesIsCountedAndCoveredByTheRetry)
    {
        LinkLayerPair pair;
        pair.start(T0);
        const std::array<std::uint8_t, 1> envelope{1};
        const SysTime sent = T0 + LATER;
        const SysTime beaconDue = T0 + TIMING.beaconPeriod;
        ASSERT_LT(LATER + TIMING.ackTimeout, TIMING.beaconPeriod);
        pair.linkB.setRefusing(true);

        // A refused send is as a lost one: send() answers OK.
        EXPECT_EQ(pair.b().send(A, Delivery::ACKED, envelope, sent), LinkLayer::SendResult::OK);
        EXPECT_EQ(pair.b().send(A, Delivery::NO_ACK, envelope, sent), LinkLayer::SendResult::OK);
        EXPECT_EQ(pair.b().counters().transportRefused, 2U);
        static_cast<void>(pair.b().process(beaconDue));
        EXPECT_EQ(pair.b().counters().transportRefused, 4U); // the retry of the DATA, the beacon

        pair.linkB.setRefusing(false);
        static_cast<void>(pair.b().process(beaconDue + TIMING.ackTimeout));
        pair.pump(beaconDue + TIMING.ackTimeout);

        EXPECT_EQ(pair.listenerA.count(Kind::ENVELOPE), 1U); // the DATA; the DATA_NO_ACK is lost
        EXPECT_EQ(pair.b().counters().transportRefused, 4U);
        EXPECT_EQ(pair.b().counters().failedAfterRetries, 0U);
    }

    /** @brief A link that sends nothing and refuses a fixed count of blocks at each flush */
    class RefusingAtFlushLink final : public AbsLink
    {
      public:
        explicit RefusingAtFlushLink(std::size_t refused)
            : m_refused(refused)
        {
        }

        [[nodiscard]] StartResult start(AbsLinkListener & /*listener*/) override
        {
            return StartResult::OK;
        }

        void stop() override
        {
        }

        void receivePending() override
        {
        }

        [[nodiscard]] SendResult send(Neighbour /*to*/,
                                      std::span<const std::uint8_t> /*block*/) override
        {
            return SendResult::OK;
        }

        [[nodiscard]] SendResult broadcast(std::span<const std::uint8_t> /*block*/) override
        {
            return SendResult::OK;
        }

        [[nodiscard]] std::size_t flush() override
        {
            return m_refused;
        }

        [[nodiscard]] TransportCounters counters() const override
        {
            return {};
        }

      private:
        std::size_t m_refused;
    };

    TEST(LinkLayer, TheBlocksTheLinkRefusesAtTheFlushAreCounted)
    {
        constexpr std::size_t REFUSED = 3;
        RefusingAtFlushLink link{REFUSED};
        std::array<NeighbourEntry, 1> neighbours{};
        std::array<InFlightFrame, 1> inFlight{};
        LinkLayer layer{0,
                        link,
                        TIMING,
                        MAX_IN_FLIGHT_PER_NEIGHBOUR,
                        A_START,
                        LinkLayerStorage{.neighbours = neighbours, .inFlight = inFlight}};
        ASSERT_EQ(layer.counters().transportRefused, 0U);

        layer.flush();

        EXPECT_EQ(layer.counters().transportRefused, REFUSED);
        layer.flush();
        EXPECT_EQ(layer.counters().transportRefused, 2 * REFUSED);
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

        pair.makeB(NEW_START);
        pair.b().start(pair.listenerB, restart);
        runUntil(pair, restart, T0 + seconds(1));

        EXPECT_EQ(pair.listenerB.count(Kind::ENVELOPE), 0U);
        EXPECT_EQ(pair.a().counters().failedAfterRetries, 1U);
        EXPECT_EQ(pair.linkA.countSent(LinkKind::DATA), 1U); // failed at the beacon, not retried
        EXPECT_TRUE(pair.a().isUp(B));
        EXPECT_TRUE(pair.b().isUp(A));
        EXPECT_TRUE(pair.a().hasRoom(B));
    }

    TEST(LinkLayer, ABeaconWithAnotherStartFromANeighbourUpIsARestart)
    {
        constexpr std::size_t COUNT = 3;
        LinkLayerPair pair;
        pair.start(T0);
        const SysTime sent = T0 + STEP;
        ASSERT_EQ(sendNumbered(pair.b(), A, 0, COUNT, sent), COUNT);
        pair.linkA.dropNext(1, LinkKind::DATA);
        ASSERT_EQ(pair.a().send(B, Delivery::ACKED, numbered(COUNT), sent),
                  LinkLayer::SendResult::OK);
        pair.pump(sent);
        ASSERT_EQ(pair.listenerA.count(Kind::ENVELOPE), COUNT);
        pair.listenerA.clear();
        const SysTime restart = sent + STEP;

        // B starts again, its ids from 0: A finds the restart at its first beacon.
        pair.makeB(NEW_START);
        pair.b().start(pair.listenerB, restart);
        pair.pump(restart);

        EXPECT_EQ(pair.listenerA.kinds(), (std::vector<Kind>{Kind::DOWN, Kind::UP}));
        EXPECT_EQ(pair.a().counters().failedAfterRetries, 1U); // the DATA in flight to the old B
        EXPECT_TRUE(pair.b().isUp(A));
        ASSERT_EQ(sendNumbered(pair.b(), A, 0, COUNT, restart), COUNT);
        pair.pump(restart);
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
        constexpr int LAST_KIND = 9;        // one past the last kind known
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

    /** @brief Sends envelopes from a layer to a neighbour while send() would take them */
    void fillWindow(LinkLayer &layer, Neighbour to, SysTime now)
    {
        const std::array<std::uint8_t, 1> envelope{1};
        while (layer.hasRoom(to) &&
               layer.send(to, Delivery::ACKED, envelope, now) == LinkLayer::SendResult::OK)
        {
        }
    }

    TEST(LinkLayer, OneStaleNackUnderLoadBothWaysPutsTheLinkDownOnce)
    {
        // Both sides keep their window full, and a NACK of B left in transit reaches A while up.
        // A goes down once and greets B; B, greeted by nothing, never goes down.
        constexpr std::size_t STEPS = 4000;
        constexpr std::size_t BLOCKS_PER_MS = 50;
        LinkLayerPair pair;
        pair.start(T0);
        SysTime now = T0 + LATER;
        fillWindow(pair.a(), B, now);
        fillWindow(pair.b(), A, now);
        const std::array<std::uint8_t, 2> nack{byteOf(LinkKind::NACK), 0};
        pair.linkA.inject(B, nack);

        for (std::size_t step = 0; step < STEPS; ++step)
        {
            static_cast<void>(pair.deliverOneToA(now));
            static_cast<void>(pair.deliverOneToB(now));
            fillWindow(pair.a(), B, now);
            fillWindow(pair.b(), A, now);
            if (step % BLOCKS_PER_MS == BLOCKS_PER_MS - 1)
            {
                now += milliseconds(1);
                static_cast<void>(pair.a().process(now));
                static_cast<void>(pair.b().process(now));
            }
        }

        EXPECT_EQ(pair.listenerA.count(Kind::DOWN), 1U);
        EXPECT_EQ(pair.listenerB.count(Kind::DOWN), 0U);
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
