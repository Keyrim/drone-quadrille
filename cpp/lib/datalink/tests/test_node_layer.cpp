#include "layer_rig.hpp"

#include "datalink/constants/datalink_constants.hpp"
#include "datalink/constants/link_timings.hpp"
#include "datalink/models/destination.hpp"
#include "datalink/models/envelope.hpp"
#include "datalink/models/node_entry.hpp"
#include "datalink/models/route.hpp"
#include "datalink/services/link_layer.hpp"
#include "datalink/services/node_layer.hpp"
#include "datalink/types/delivery.hpp"
#include "datalink/types/link_kind.hpp"
#include "datalink/types/neighbour.hpp"
#include "datalink/types/node_id.hpp"
#include "datalink/types/node_type.hpp"
#include "datalink/utilities/envelope_codec.hpp"

#include <act_os/clock.hpp>

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <iterator>
#include <optional>
#include <span>
#include <vector>

namespace quadrille::datalink
{
namespace
{

    using SysTime = LayerRig::SysTime;
    using Kind = LayerRig::Event::Kind;
    using Node = LayerRig::Node;
    using Link = LayerRig::Link;
    using SendResult = NodeLayer::SendResult;

    constexpr NodeId A_ID = 0xA0;
    constexpr NodeId B_ID = 0xB0;
    constexpr NodeId G_ID = 0x60;
    constexpr NodeId D1_ID = 0xD1;
    constexpr NodeId D2_ID = 0xD2;
    constexpr NodeId STRANGER_ID = 0x99;
    constexpr Neighbour STRANGER = 0x99;
    /** @brief The start number of a node that starts again: held by no node of the rig */
    constexpr std::uint32_t NEW_START = 0x100;
    constexpr std::uint32_t TEST_NO_ACK_ID = FIRST_TEST_MESSAGE_ID;
    constexpr std::uint32_t TEST_ACKED_ID = FIRST_TEST_MESSAGE_ID + 1;
    constexpr SysTime T0 = LayerRig::T0;
    /** @brief More blocks than a test ever sends: a drop of them all */
    constexpr std::size_t EVERY_BLOCK = 1000;
    /** @brief Long enough for a link up again to be seen, on any timing */
    constexpr std::chrono::seconds LONG_ENOUGH{2};
    const std::vector<std::uint8_t> PAYLOAD{1, 2, 3};
    /** @brief Any display offset */
    constexpr std::chrono::seconds DISPLAY_OFFSET{7};

    /** @brief An envelope, encoded */
    std::vector<std::uint8_t> encode(NodeId source,
                                     Destination destination,
                                     std::uint32_t messageId,
                                     std::span<const std::uint8_t> payload)
    {
        Envelope envelope;
        envelope.source = source;
        envelope.destination = destination;
        envelope.messageId = messageId;
        std::ranges::copy(payload, envelope.payload.begin());
        envelope.payloadSize = payload.size();
        std::array<std::uint8_t, LinkLayer::MAX_ENVELOPE_SIZE> bytes{};
        const std::size_t size = codec::encodeEnvelope(envelope, bytes);
        return {bytes.begin(), std::next(bytes.begin(), static_cast<std::ptrdiff_t>(size))};
    }

    /** @brief Counts the announcements of a node that a link gave to its layer */
    std::size_t announcementsFrom(const Link &link, NodeId node)
    {
        return static_cast<std::size_t>(
            std::ranges::count_if(link.received, [node](const std::vector<std::uint8_t> &block) {
                if (block.empty() ||
                    block.front() != static_cast<std::uint8_t>(LinkKind::DATA_NO_ACK))
                {
                    return false;
                }
                const std::optional<Envelope> envelope =
                    codec::decodeEnvelope(std::span(block).subspan(1));
                return envelope.has_value() && envelope->messageId == ANNOUNCEMENT_ID &&
                       envelope->source == node;
            }));
    }

    /** @brief A HELLO as a neighbour sends it: [kind][version][start, big-endian] */
    std::vector<std::uint8_t> hello(std::uint8_t version, std::uint32_t start)
    {
        constexpr unsigned BYTE = 8;
        return {static_cast<std::uint8_t>(LinkKind::HELLO),
                version,
                static_cast<std::uint8_t>(start >> (3 * BYTE)),
                static_cast<std::uint8_t>(start >> (2 * BYTE)),
                static_cast<std::uint8_t>(start >> BYTE),
                static_cast<std::uint8_t>(start)};
    }

    /** @brief A drone A and the ground B, A greeting B */
    struct TwoNodes
    {
        TwoNodes()
        {
            rig.connect(a, b);
            rig.start();
        }

        LayerRig rig;
        Node &a = rig.addNode(A_ID, NodeType::FLIGHT_CONTROLLER);
        Node &b = rig.addNode(B_ID, NodeType::BACKEND);
    };

    /** @brief A drone A, a gateway G and the ground B: A - G - B */
    struct ThreeNodes
    {
        ThreeNodes()
        {
            rig.connect(a, g);
            rig.connect(g, b);
            rig.start();
            rig.advance(ANNOUNCE_PERIOD);
        }

        LayerRig rig;
        Node &a = rig.addNode(A_ID, NodeType::FLIGHT_CONTROLLER);
        Node &g = rig.addNode(G_ID, NodeType::GATEWAY);
        Node &b = rig.addNode(B_ID, NodeType::BACKEND);
    };

    TEST(NodeLayer, ANodeAppearsByItsAnnouncement)
    {
        TwoNodes nodes;
        nodes.a.displayOffset = DISPLAY_OFFSET;

        nodes.rig.advance(ANNOUNCE_PERIOD);

        const std::vector<LayerRig::Event> aAtB = nodes.b.listener.about(Kind::APPEARED, A_ID);
        ASSERT_EQ(aAtB.size(), 1U);
        EXPECT_EQ(aAtB[0].type, NodeType::FLIGHT_CONTROLLER);
        EXPECT_LE(aAtB[0].time, T0 + ANNOUNCE_PERIOD);
        const std::vector<LayerRig::Event> bAtA = nodes.a.listener.about(Kind::APPEARED, B_ID);
        ASSERT_EQ(bAtA.size(), 1U);
        EXPECT_EQ(bAtA[0].type, NodeType::BACKEND);
        EXPECT_LE(bAtA[0].time, T0 + ANNOUNCE_PERIOD);
        const NodeEntry *entry = nodes.b.layer().nodes().find(A_ID);
        ASSERT_NE(entry, nullptr);
        EXPECT_FALSE(entry->lost);
        EXPECT_EQ(entry->start, 1U);
        EXPECT_EQ(entry->route, (Route{.link = 0, .neighbour = nodes.a.link(0).address}));
        EXPECT_EQ(entry->displayOffset, std::optional<act::os::Clock::duration>{DISPLAY_OFFSET});
    }

    TEST(NodeLayer, ANodeIsLostAfterLostAfter)
    {
        TwoNodes nodes;
        ASSERT_EQ(nodes.b.listener.about(Kind::APPEARED, A_ID).size(), 1U); // heard at T0
        nodes.a.link(0).memory.dropNext(EVERY_BLOCK, LinkKind::DATA_NO_ACK);

        nodes.rig.advance(LOST_AFTER - TICK_PERIOD);
        EXPECT_TRUE(nodes.b.listener.about(Kind::LOST, A_ID).empty());
        nodes.rig.advance(TICK_PERIOD);

        const std::vector<LayerRig::Event> lost = nodes.b.listener.about(Kind::LOST, A_ID);
        ASSERT_EQ(lost.size(), 1U);
        EXPECT_EQ(lost[0].type, NodeType::FLIGHT_CONTROLLER);
        EXPECT_EQ(lost[0].time, T0 + LOST_AFTER);
        EXPECT_TRUE(nodes.b.layer().nodes().find(A_ID)->lost);
        EXPECT_TRUE(nodes.b.link(0).layer().isUp(nodes.a.link(0).address)); // lost by silence
    }

    TEST(NodeLayer, ANodeIsLostAtOnceWhenItsNeighbourGoesDown)
    {
        LayerRig rig{UART_TIMING};
        Node &a = rig.addNode(A_ID, NodeType::FLIGHT_CONTROLLER);
        Node &b = rig.addNode(B_ID, NodeType::BACKEND);
        rig.connect(a, b);
        rig.start();
        rig.advance(ANNOUNCE_PERIOD);
        const SysTime down = rig.now();
        a.link(0).memory.setDown(true);

        while (b.link(0).layer().isUp(a.link(0).address) && rig.now() < down + LONG_ENOUGH)
        {
            rig.advance(TICK_PERIOD);
        }

        ASSERT_FALSE(b.link(0).layer().isUp(a.link(0).address));
        const std::vector<LayerRig::Event> lost = b.listener.about(Kind::LOST, A_ID);
        ASSERT_EQ(lost.size(), 1U);
        EXPECT_EQ(lost[0].time, rig.now()); // in the turn the neighbour went down
        EXPECT_LT(rig.now(), down + LOST_AFTER);
        EXPECT_TRUE(b.layer().nodes().find(A_ID)->lost);
    }

    TEST(NodeLayer, ARestartIsReportedLostThenAppeared)
    {
        TwoNodes nodes;
        nodes.rig.advance(ANNOUNCE_PERIOD);
        nodes.b.listener.clear();

        nodes.rig.restart(nodes.a, NEW_START);
        nodes.rig.advance(ANNOUNCE_PERIOD);

        EXPECT_EQ(nodes.b.listener.kindsAbout(A_ID),
                  (std::vector<Kind>{Kind::LOST, Kind::APPEARED}));
        const NodeEntry *entry = nodes.b.layer().nodes().find(A_ID);
        ASSERT_NE(entry, nullptr);
        EXPECT_EQ(entry->start, NEW_START);
        EXPECT_FALSE(entry->lost);
    }

    TEST(NodeLayer, ARestartBehindARelayIsReportedLostThenAppeared)
    {
        ThreeNodes nodes;
        ASSERT_EQ(nodes.b.listener.about(Kind::APPEARED, A_ID).size(), 1U);
        nodes.b.listener.clear();
        const SysTime restart = nodes.rig.now();

        // The link of B stays up: only its announcement tells B that A started again.
        nodes.rig.restart(nodes.a, NEW_START);
        nodes.rig.advance(ANNOUNCE_PERIOD);

        EXPECT_EQ(nodes.b.listener.kindsAbout(A_ID),
                  (std::vector<Kind>{Kind::LOST, Kind::APPEARED}));
        const std::vector<LayerRig::Event> lost = nodes.b.listener.about(Kind::LOST, A_ID);
        ASSERT_EQ(lost.size(), 1U);
        EXPECT_LE(lost[0].time, restart + ANNOUNCE_PERIOD); // not by silence: LOST_AFTER is 1 s
        const NodeEntry *entry = nodes.b.layer().nodes().find(A_ID);
        ASSERT_NE(entry, nullptr);
        EXPECT_EQ(entry->start, NEW_START);
        EXPECT_FALSE(entry->lost);
    }

    TEST(NodeLayer, AMessageFromANodeNotHeardIsDroppedAndCounted)
    {
        TwoNodes nodes;
        const std::vector<std::uint8_t> envelope =
            encode(STRANGER_ID, Destination::ToNode(B_ID), TEST_ACKED_ID, PAYLOAD);

        EXPECT_EQ(nodes.a.link(0).layer().send(nodes.b.link(0).address,
                                               Delivery::ACKED,
                                               envelope,
                                               nodes.rig.now()),
                  LinkLayer::SendResult::OK);
        nodes.rig.pump();

        EXPECT_EQ(nodes.b.layer().counters().unknownSource, 1U);
        EXPECT_TRUE(nodes.b.listener.about(Kind::MESSAGE, STRANGER_ID).empty());
    }

    TEST(NodeLayer, AMessageToATypeGoesToEachNeighbourOnce)
    {
        LayerRig rig;
        Node &b = rig.addNode(B_ID, NodeType::BACKEND);
        Node &d1 = rig.addNode(D1_ID, NodeType::FLIGHT_CONTROLLER);
        Node &d2 = rig.addNode(D2_ID, NodeType::FLIGHT_CONTROLLER);
        rig.connect(d1, b);
        rig.join(d2, b, 0);
        rig.start();
        rig.advance(ANNOUNCE_PERIOD);

        EXPECT_EQ(b.layer().send(Destination::EveryNodeOf(NodeType::FLIGHT_CONTROLLER),
                                 TEST_ACKED_ID,
                                 Delivery::ACKED,
                                 PAYLOAD,
                                 rig.now()),
                  SendResult::OK);
        rig.pump();

        EXPECT_EQ(b.link(0).memory.countSent(LinkKind::DATA), 2U);
        const std::vector<LayerRig::Event> atD1 = d1.listener.about(Kind::MESSAGE, B_ID);
        const std::vector<LayerRig::Event> atD2 = d2.listener.about(Kind::MESSAGE, B_ID);
        ASSERT_EQ(atD1.size(), 1U);
        ASSERT_EQ(atD2.size(), 1U);
        EXPECT_EQ(atD1[0].messageId, TEST_ACKED_ID);
        EXPECT_EQ(atD1[0].payload, PAYLOAD);
        EXPECT_EQ(atD2[0].payload, PAYLOAD);
    }

    TEST(NodeLayer, AMessageToATypeGoesOnceToANeighbourBehindWhichAreSeveralNodes)
    {
        LayerRig rig;
        Node &b = rig.addNode(B_ID, NodeType::BACKEND);
        Node &g = rig.addNode(G_ID, NodeType::GATEWAY);
        Node &d1 = rig.addNode(D1_ID, NodeType::FLIGHT_CONTROLLER);
        Node &d2 = rig.addNode(D2_ID, NodeType::FLIGHT_CONTROLLER);
        rig.connect(g, b);
        rig.connect(d1, g);
        rig.join(d2, g, 1);
        rig.start();
        rig.advance(ANNOUNCE_PERIOD);
        ASSERT_NE(b.layer().nodes().find(D1_ID), nullptr);
        ASSERT_NE(b.layer().nodes().find(D2_ID), nullptr);

        EXPECT_EQ(b.layer().send(Destination::EveryNodeOf(NodeType::FLIGHT_CONTROLLER),
                                 TEST_ACKED_ID,
                                 Delivery::ACKED,
                                 PAYLOAD,
                                 rig.now()),
                  SendResult::OK);
        rig.pump();

        EXPECT_EQ(b.link(0).memory.countSent(LinkKind::DATA), 1U); // to G, for both
        EXPECT_EQ(g.link(1).memory.countSent(LinkKind::DATA), 2U); // to D1 and to D2
        EXPECT_EQ(d1.listener.about(Kind::MESSAGE, B_ID).size(), 1U);
        EXPECT_EQ(d2.listener.about(Kind::MESSAGE, B_ID).size(), 1U);
        EXPECT_TRUE(g.listener.about(Kind::MESSAGE, B_ID).empty());
    }

    TEST(NodeLayer, AMessageToATypeWithNoNodeIsDroppedAndCounted)
    {
        TwoNodes nodes;
        nodes.rig.advance(ANNOUNCE_PERIOD);

        EXPECT_EQ(nodes.a.layer().send(Destination::EveryNodeOf(NodeType::GATEWAY),
                                       TEST_ACKED_ID,
                                       Delivery::ACKED,
                                       PAYLOAD,
                                       nodes.rig.now()),
                  SendResult::NO_NODE_OF_TYPE);

        EXPECT_EQ(nodes.a.layer().counters().noNodeOfType, 1U);
        EXPECT_EQ(nodes.a.link(0).memory.countSent(LinkKind::DATA), 0U);
    }

    TEST(NodeLayer, AMessageToANodeUnknownOrLostIsDroppedAndCounted)
    {
        TwoNodes nodes;
        nodes.a.link(0).memory.dropNext(EVERY_BLOCK, LinkKind::DATA_NO_ACK);
        nodes.rig.advance(LOST_AFTER);
        ASSERT_NE(nodes.b.layer().nodes().find(A_ID), nullptr);
        ASSERT_TRUE(nodes.b.layer().nodes().find(A_ID)->lost);

        EXPECT_EQ(nodes.b.layer().send(Destination::ToNode(A_ID),
                                       TEST_ACKED_ID,
                                       Delivery::ACKED,
                                       PAYLOAD,
                                       nodes.rig.now()),
                  SendResult::NO_ROUTE);
        EXPECT_EQ(nodes.b.layer().send(Destination::ToNode(STRANGER_ID),
                                       TEST_ACKED_ID,
                                       Delivery::ACKED,
                                       PAYLOAD,
                                       nodes.rig.now()),
                  SendResult::UNKNOWN_NODE);
        const std::vector<std::uint8_t> tooLarge(PAYLOAD_SIZE + 1, 1);
        EXPECT_EQ(nodes.b.layer().send(Destination::ToNode(A_ID),
                                       TEST_ACKED_ID,
                                       Delivery::ACKED,
                                       tooLarge,
                                       nodes.rig.now()),
                  SendResult::TOO_LARGE);

        EXPECT_EQ(nodes.b.layer().counters().noRoute, 2U);
        EXPECT_EQ(nodes.b.link(0).memory.countSent(LinkKind::DATA), 0U);
    }

    TEST(NodeLayer, TheMiddleNodeRelaysBothWays)
    {
        ThreeNodes nodes;
        ASSERT_EQ(nodes.a.listener.about(Kind::APPEARED, B_ID).size(), 1U);
        ASSERT_EQ(nodes.b.listener.about(Kind::APPEARED, A_ID).size(), 1U);
        EXPECT_EQ(nodes.a.layer().nodes().find(B_ID)->route,
                  (Route{.link = 0, .neighbour = nodes.g.link(0).address}));
        EXPECT_EQ(nodes.b.layer().nodes().find(A_ID)->route,
                  (Route{.link = 0, .neighbour = nodes.g.link(1).address}));
        const std::vector<std::uint8_t> back{4, 5};

        EXPECT_EQ(nodes.a.layer().send(Destination::ToNode(B_ID),
                                       TEST_ACKED_ID,
                                       Delivery::ACKED,
                                       PAYLOAD,
                                       nodes.rig.now()),
                  SendResult::OK);
        nodes.rig.pump();
        EXPECT_EQ(nodes.b.layer().send(Destination::ToNode(A_ID),
                                       TEST_ACKED_ID,
                                       Delivery::ACKED,
                                       back,
                                       nodes.rig.now()),
                  SendResult::OK);
        nodes.rig.pump();

        const std::vector<LayerRig::Event> atB = nodes.b.listener.about(Kind::MESSAGE, A_ID);
        ASSERT_EQ(atB.size(), 1U);
        EXPECT_EQ(atB[0].payload, PAYLOAD);
        const std::vector<LayerRig::Event> atA = nodes.a.listener.about(Kind::MESSAGE, B_ID);
        ASSERT_EQ(atA.size(), 1U);
        EXPECT_EQ(atA[0].payload, back);
        // ACKED on each hop, as it came
        EXPECT_EQ(nodes.g.link(1).memory.countSent(LinkKind::DATA), 1U);
        EXPECT_EQ(nodes.g.link(0).memory.countSent(LinkKind::DATA), 1U);
        EXPECT_EQ(nodes.g.listener.about(Kind::MESSAGE, A_ID).size(), 0U);
        EXPECT_EQ(nodes.g.listener.about(Kind::MESSAGE, B_ID).size(), 0U);

        // NO_ACK on each hop, as it came
        const std::size_t noAckBefore = nodes.g.link(1).memory.countSent(LinkKind::DATA_NO_ACK);
        EXPECT_EQ(nodes.a.layer().send(Destination::ToNode(B_ID),
                                       TEST_NO_ACK_ID,
                                       Delivery::NO_ACK,
                                       PAYLOAD,
                                       nodes.rig.now()),
                  SendResult::OK);
        nodes.rig.pump();
        EXPECT_EQ(nodes.b.listener.about(Kind::MESSAGE, A_ID).size(), 2U);
        EXPECT_EQ(nodes.g.link(1).memory.countSent(LinkKind::DATA_NO_ACK), noAckBefore + 1);
        EXPECT_EQ(nodes.g.link(1).memory.countSent(LinkKind::DATA), 1U);
    }

    TEST(NodeLayer, TheRelayForwardsAnAnnouncementToItsOtherLinksOnly)
    {
        ThreeNodes nodes;

        nodes.rig.advance(4 * ANNOUNCE_PERIOD);

        EXPECT_GT(announcementsFrom(nodes.b.link(0), A_ID), 0U);
        EXPECT_GT(announcementsFrom(nodes.a.link(0), B_ID), 0U);
        EXPECT_EQ(announcementsFrom(nodes.a.link(0), A_ID), 0U);
        EXPECT_EQ(announcementsFrom(nodes.b.link(0), B_ID), 0U);
    }

    TEST(NodeLayer, ARelayedMessageIsCounted)
    {
        ThreeNodes nodes;
        nodes.rig.advance(4 * ANNOUNCE_PERIOD);
        // The announcements the relay forwards are not messages.
        EXPECT_EQ(nodes.g.layer().counters().relayed, 0U);

        EXPECT_EQ(nodes.a.layer().send(Destination::ToNode(B_ID),
                                       TEST_ACKED_ID,
                                       Delivery::ACKED,
                                       PAYLOAD,
                                       nodes.rig.now()),
                  SendResult::OK);
        nodes.rig.pump();
        EXPECT_EQ(nodes.g.layer().counters().relayed, 1U);

        EXPECT_EQ(nodes.b.layer().send(Destination::EveryNodeOf(NodeType::FLIGHT_CONTROLLER),
                                       TEST_NO_ACK_ID,
                                       Delivery::NO_ACK,
                                       PAYLOAD,
                                       nodes.rig.now()),
                  SendResult::OK);
        nodes.rig.pump();
        EXPECT_EQ(nodes.g.layer().counters().relayed, 2U);

        // A message for the relay itself, to its node or to its type, goes no further.
        EXPECT_EQ(nodes.a.layer().send(Destination::ToNode(G_ID),
                                       TEST_ACKED_ID,
                                       Delivery::ACKED,
                                       PAYLOAD,
                                       nodes.rig.now()),
                  SendResult::OK);
        EXPECT_EQ(nodes.a.layer().send(Destination::EveryNodeOf(NodeType::GATEWAY),
                                       TEST_ACKED_ID,
                                       Delivery::ACKED,
                                       PAYLOAD,
                                       nodes.rig.now()),
                  SendResult::OK);
        nodes.rig.pump();
        EXPECT_EQ(nodes.g.listener.about(Kind::MESSAGE, A_ID).size(), 2U);
        EXPECT_EQ(nodes.g.layer().counters().relayed, 2U);
        EXPECT_EQ(nodes.a.layer().counters().relayed, 0U);
        EXPECT_EQ(nodes.b.layer().counters().relayed, 0U);
    }

    TEST(NodeLayer, AMessageWithNoRouteIsDroppedAndCounted)
    {
        ThreeNodes nodes;
        const std::vector<std::uint8_t> envelope =
            encode(A_ID, Destination::ToNode(STRANGER_ID), TEST_ACKED_ID, PAYLOAD);

        EXPECT_EQ(nodes.a.link(0).layer().send(nodes.g.link(0).address,
                                               Delivery::ACKED,
                                               envelope,
                                               nodes.rig.now()),
                  LinkLayer::SendResult::OK);
        nodes.rig.pump();

        EXPECT_EQ(nodes.g.layer().counters().noRoute, 1U);
        EXPECT_EQ(nodes.g.layer().counters().unknownSource, 0U);
        EXPECT_EQ(nodes.g.link(1).memory.countSent(LinkKind::DATA), 0U);
    }

    TEST(NodeLayer, TheGroundWithOneLinkRelaysNothingBetweenDrones)
    {
        LayerRig rig;
        Node &b = rig.addNode(B_ID, NodeType::BACKEND);
        Node &d1 = rig.addNode(D1_ID, NodeType::FLIGHT_CONTROLLER);
        Node &d2 = rig.addNode(D2_ID, NodeType::FLIGHT_CONTROLLER);
        rig.connect(d1, b);
        rig.join(d2, b, 0);
        rig.start();
        rig.advance(ANNOUNCE_PERIOD);
        ASSERT_NE(b.layer().nodes().find(D2_ID), nullptr);
        EXPECT_EQ(d1.layer().nodes().find(D2_ID), nullptr); // its announcements stay at B
        const Neighbour toB = b.link(0).address;

        EXPECT_EQ(d1.link(0).layer().send(
                      toB,
                      Delivery::ACKED,
                      encode(D1_ID, Destination::ToNode(D2_ID), TEST_ACKED_ID, PAYLOAD),
                      rig.now()),
                  LinkLayer::SendResult::OK);
        EXPECT_EQ(
            d1.link(0).layer().send(toB,
                                    Delivery::ACKED,
                                    encode(D1_ID,
                                           Destination::EveryNodeOf(NodeType::FLIGHT_CONTROLLER),
                                           TEST_ACKED_ID,
                                           PAYLOAD),
                                    rig.now()),
            LinkLayer::SendResult::OK);
        rig.pump();

        EXPECT_EQ(b.layer().counters().noRoute, 1U);
        EXPECT_EQ(b.layer().counters().noNodeOfType, 1U);
        EXPECT_EQ(b.link(0).memory.countSent(LinkKind::DATA), 0U);
        EXPECT_TRUE(d2.listener.about(Kind::MESSAGE, D1_ID).empty());
    }

    TEST(NodeLayer, AFullTableIgnoresANewNodeAndCountsIt)
    {
        LayerRig rig;
        Node &b = rig.addNode(B_ID, NodeType::BACKEND, 1);
        Node &d1 = rig.addNode(D1_ID, NodeType::FLIGHT_CONTROLLER);
        Node &d2 = rig.addNode(D2_ID, NodeType::FLIGHT_CONTROLLER);
        rig.connect(d1, b);
        rig.join(d2, b, 0);

        rig.start(); // each drone announces itself once, as it comes up

        EXPECT_EQ(b.layer().counters().tableFull, 1U);
        const auto full = std::ranges::find_if(b.listener.events(), [](const LayerRig::Event &e) {
            return e.kind == Kind::TABLE_FULL;
        });
        ASSERT_NE(full, b.listener.events().end());
        const NodeId ignored = full->node;
        const NodeId kept = ignored == D1_ID ? D2_ID : D1_ID;
        EXPECT_TRUE(ignored == D1_ID || ignored == D2_ID);
        EXPECT_EQ(b.layer().nodes().find(ignored), nullptr);
        EXPECT_NE(b.layer().nodes().find(kept), nullptr);
        EXPECT_TRUE(b.listener.about(Kind::APPEARED, ignored).empty());
    }

    TEST(NodeLayer, AnEnvelopeThatDoesNotDecodeIsDroppedAndCounted)
    {
        TwoNodes nodes;
        const std::vector<std::uint8_t> garbage{0xFF, 0xFF, 0xFF};
        const std::vector<std::uint8_t> badAnnouncement =
            encode(A_ID, Destination::ToNode(0), ANNOUNCEMENT_ID, garbage);
        const Neighbour b = nodes.b.link(0).address;

        EXPECT_EQ(nodes.a.link(0).layer().send(b, Delivery::NO_ACK, garbage, nodes.rig.now()),
                  LinkLayer::SendResult::OK);
        EXPECT_EQ(
            nodes.a.link(0).layer().send(b, Delivery::NO_ACK, badAnnouncement, nodes.rig.now()),
            LinkLayer::SendResult::OK);
        nodes.rig.pump();

        EXPECT_EQ(nodes.b.layer().counters().malformed, 2U);
        EXPECT_EQ(nodes.b.listener.about(Kind::MESSAGE, A_ID).size(), 0U);
    }

    TEST(NodeLayer, AnIncompatibleNeighbourIsTold)
    {
        TwoNodes nodes;
        constexpr std::uint8_t OTHER_VERSION = PROTOCOL_VERSION + 1;

        nodes.b.link(0).memory.inject(STRANGER, hello(OTHER_VERSION, 1));
        nodes.rig.pump();

        ASSERT_EQ(nodes.b.listener.events().size(), 2U); // A appeared, then the stranger
        const LayerRig::Event &event = nodes.b.listener.events().back();
        EXPECT_EQ(event.kind, Kind::INCOMPATIBLE);
        EXPECT_EQ(event.link, 0U);
        EXPECT_EQ(event.neighbour, STRANGER);
        EXPECT_EQ(event.version, OTHER_VERSION);
    }

    TEST(NodeLayer, ABlockTheLinkLayerRefusesIsCountedAndHasRoomTowardsSaysSo)
    {
        TwoNodes nodes;
        nodes.rig.advance(ANNOUNCE_PERIOD);
        EXPECT_TRUE(nodes.a.layer().hasRoomTowards(B_ID));
        nodes.b.link(0).memory.dropNext(EVERY_BLOCK, LinkKind::ACK);

        for (std::size_t sent = 0; sent < MAX_IN_FLIGHT_PER_NEIGHBOUR; ++sent)
        {
            EXPECT_EQ(nodes.a.layer().send(Destination::EveryNodeOf(NodeType::BACKEND),
                                           TEST_ACKED_ID,
                                           Delivery::ACKED,
                                           PAYLOAD,
                                           nodes.rig.now()),
                      SendResult::OK);
        }
        EXPECT_FALSE(nodes.a.layer().hasRoomTowards(B_ID));
        EXPECT_EQ(nodes.a.layer().send(Destination::ToNode(B_ID),
                                       TEST_ACKED_ID,
                                       Delivery::ACKED,
                                       PAYLOAD,
                                       nodes.rig.now()),
                  SendResult::OK);

        EXPECT_EQ(nodes.a.layer().counters().linkRefused, 1U);
        EXPECT_EQ(nodes.a.link(0).layer().counters().refusedWindowFull, 1U);
    }

    TEST(NodeLayer, HasRoomTowardsANodeHeard)
    {
        TwoNodes nodes;
        nodes.rig.advance(ANNOUNCE_PERIOD);

        EXPECT_TRUE(nodes.a.layer().hasRoomTowards(B_ID));
    }

    TEST(NodeLayer, HasNoRoomTowardsANodeUnknownOrLost)
    {
        TwoNodes nodes;
        nodes.b.link(0).memory.dropNext(EVERY_BLOCK, LinkKind::DATA_NO_ACK); // B heard at T0 only
        ASSERT_TRUE(nodes.a.layer().hasRoomTowards(B_ID));
        EXPECT_FALSE(nodes.a.layer().hasRoomTowards(STRANGER_ID));

        nodes.rig.advance(LOST_AFTER);

        ASSERT_TRUE(nodes.a.layer().nodes().find(B_ID)->lost);
        EXPECT_FALSE(nodes.a.layer().hasRoomTowards(B_ID));
    }

    TEST(NodeLayer, HasNoRoomTowardsANodeWhoseWindowIsFull)
    {
        TwoNodes nodes;
        nodes.rig.advance(ANNOUNCE_PERIOD);
        nodes.b.link(0).memory.dropNext(EVERY_BLOCK, LinkKind::ACK);

        for (std::size_t sent = 0; sent < MAX_IN_FLIGHT_PER_NEIGHBOUR; ++sent)
        {
            ASSERT_TRUE(nodes.a.layer().hasRoomTowards(B_ID));
            EXPECT_EQ(nodes.a.layer().send(Destination::ToNode(B_ID),
                                           TEST_ACKED_ID,
                                           Delivery::ACKED,
                                           PAYLOAD,
                                           nodes.rig.now()),
                      SendResult::OK);
        }

        EXPECT_FALSE(nodes.a.layer().hasRoomTowards(B_ID));
    }

    TEST(NodeLayer, ProcessReturnsTheNextAnnouncementOrTheNextLoss)
    {
        TwoNodes nodes;
        nodes.a.link(0).memory.dropNext(EVERY_BLOCK, LinkKind::DATA_NO_ACK); // A heard at T0 only
        // B announces at its first turn, T0 + TICK_PERIOD, then every ANNOUNCE_PERIOD.
        const SysTime firstAnnounce = T0 + TICK_PERIOD;

        nodes.rig.advance(2 * ANNOUNCE_PERIOD);
        EXPECT_EQ(nodes.b.layer().process(nodes.rig.now(), std::nullopt),
                  firstAnnounce + (2 * ANNOUNCE_PERIOD));

        // The next announcement, at T0 + 1010 ms, comes after the loss of A
        const SysTime beforeTheLoss = T0 + std::chrono::milliseconds(900);
        nodes.rig.advance(beforeTheLoss - nodes.rig.now());
        EXPECT_EQ(nodes.b.layer().process(nodes.rig.now(), std::nullopt), T0 + LOST_AFTER);
    }

} // namespace
} // namespace quadrille::datalink
