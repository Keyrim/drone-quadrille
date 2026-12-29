#include "bulk_memory_link.hpp"
#include "datalink_fixture.hpp"

#include "datalink/constants/bulk_constants.hpp"
#include "datalink/constants/datalink_constants.hpp"
#include "datalink/models/bulk_block.hpp"
#include "datalink/models/bulk_buffers.hpp"
#include "datalink/models/node_identity.hpp"
#include "datalink/services/abs_link.hpp"
#include "datalink/services/bulk_lane.hpp"
#include "datalink/types/neighbour.hpp"
#include "datalink/types/node_id.hpp"
#include "datalink/types/node_type.hpp"
#include "datalink/utilities/bulk_codec.hpp"
#include "datalink/utilities/crc32.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <memory>
#include <span>
#include <vector>

namespace quadrille::datalink
{
namespace
{

    using namespace std::chrono_literals;

    constexpr std::size_t DRONE_SLOTS = 8;
    constexpr std::size_t GATEWAY_SLOTS = 40;
    constexpr std::size_t GROUND_SLOTS = 64;
    constexpr NodeId OTHER_ID = 0xD2;
    constexpr NodeId TWO_LINKS_ID = 0xD3;
    constexpr Neighbour SPARE_ADDRESS = 4;
    constexpr Neighbour TWO_LINKS_ADDRESS = 5;

    // NOLINTBEGIN(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers): the blocks
    // sent and lost, and the times, are the data of the tests

    /** What the ground was given. */
    struct Ground
    {
        std::vector<std::uint32_t> numbers; // the first four bytes of each block
        std::uint32_t missing{0};
        bool isDamaged{false};
        NodeId lastOrigin{};
        std::size_t lastSize{0};

        void take(const BulkBlock &block)
        {
            std::uint32_t number = 0;
            std::memcpy(&number, block.payload.data(), sizeof number);
            numbers.push_back(number);
            missing += block.missing;
            lastOrigin = block.origin;
            lastSize = block.payload.size();
            const auto rest = block.payload.subspan(sizeof number);
            isDamaged = isDamaged || std::ranges::any_of(rest, [number](std::uint8_t byte) {
                            return byte != static_cast<std::uint8_t>(number);
                        });
        }
    };

    /** A drone, a gateway and a ground, each with its lane, drone - gateway - ground. */
    class BulkLaneTest : public DatalinkFixture
    {
      protected:
        void SetUp() override
        {
            DatalinkFixture::SetUp();
            connectThroughGateway();
            BulkMemoryLink::Connect(m_droneLink, m_gatewayDroneSide);
            BulkMemoryLink::Connect(m_gatewayGroundSide, m_groundLink);
            m_droneLane = std::make_unique<BulkLane>(m_drone.manager, m_droneBuffers.storage());
            makeGateway();
            makeGround();
            m_groundLane->deliverTo<&Ground::take>(m_received);
        }

        void TearDown() override
        {
            m_droneLane.reset();
            m_gatewayLane.reset();
            m_groundLane.reset();
        }

        /** A gateway that starts: its lane holds nothing. */
        void makeGateway()
        {
            m_gatewayLane.reset();
            m_gatewayBuffers = std::make_unique<BulkBuffers<GATEWAY_SLOTS, 2>>();
            m_gatewayLane =
                std::make_unique<BulkLane>(m_gateway.manager, m_gatewayBuffers->storage());
        }

        /** A ground that starts: its lane listens, and gives its blocks to nobody yet. */
        void makeGround()
        {
            m_groundLane.reset();
            m_groundBuffers = std::make_unique<BulkBuffers<GROUND_SLOTS, 2>>();
            m_groundLane = std::make_unique<BulkLane>(m_ground.manager, m_groundBuffers->storage());
        }

        /** Fill the next block, of a size, and send it; false when no slot is free. */
        bool fill(std::size_t size = BULK_PAYLOAD_SIZE)
        {
            const std::span<std::uint8_t> place = m_droneLane->open();
            if (place.empty())
            {
                return false;
            }
            std::ranges::fill(place.first(size), static_cast<std::uint8_t>(m_filled));
            std::memcpy(place.data(), &m_filled, sizeof m_filled);
            ++m_filled;
            m_droneLane->seal(size);
            return true;
        }

        /** Send the first block of a node that has no lane here, by an end of a link. */
        static void GiveFirstBlockOfAnotherNode(BulkMemoryLink &link, Neighbour to)
        {
            GiveBlockOfAnotherNode(link, to, 0, 0);
        }

        /** Send a block of that node, by its number and how far behind it the oldest still held
         *  is. */
        static void GiveBlockOfAnotherNode(BulkMemoryLink &link,
                                           Neighbour to,
                                           std::uint32_t sequence,
                                           std::uint8_t behind)
        {
            std::array<std::uint8_t, BULK_HEADER_SIZE + 100> block{};
            const std::span<std::uint8_t> payload = std::span{block}.subspan(BULK_HEADER_SIZE);
            codec::encodeBulkHeader({.size = payload.size(),
                                     .origin = OTHER_ID,
                                     .start = 1,
                                     .sequence = sequence,
                                     .behind = behind,
                                     .crc = checksum::crc32(payload)},
                                    std::span{block}.first<BULK_HEADER_SIZE>());
            ASSERT_EQ(link.sendBulk(to, block), AbsLink::SendResult::OK);
        }

        /** Send blocks, moving the time each time the drone has no slot, then let all come. */
        void fillAll(std::uint32_t count)
        {
            while (m_filled < count)
            {
                if (!fill())
                {
                    advance(10ms);
                }
            }
            advance(1s);
        }

        /** Send more blocks than the gateway holds before it takes its link for cut; false when the
         *  drone has no slot free for one. */
        bool fillFast()
        {
            for (int tick = 0; tick < 7; ++tick)
            {
                for (std::size_t i = 0; i < DRONE_SLOTS; ++i)
                {
                    if (!fill())
                    {
                        return false;
                    }
                }
                advance(TICK_PERIOD);
            }
            return true;
        }

        /** Every block came, once, whatever the order. */
        void expectAllOnce()
        {
            std::ranges::sort(m_received.numbers);
            ASSERT_EQ(m_received.numbers.size(), m_filled);
            for (std::uint32_t i = 0; i < m_filled; ++i)
            {
                ASSERT_EQ(m_received.numbers.at(i), i);
            }
            EXPECT_FALSE(m_received.isDamaged);
            EXPECT_EQ(m_received.missing, 0U);
        }

        std::uint32_t m_filled{0};
        Ground m_received;
        BulkMemoryLink &m_droneLink{m_drone.bulkLink()};
        BulkMemoryLink &m_gatewayDroneSide{m_gateway.bulkLink(0)};
        BulkMemoryLink &m_gatewayGroundSide{m_gateway.bulkLink(1)};
        BulkMemoryLink &m_groundLink{m_ground.bulkLink()};
        BulkBuffers<DRONE_SLOTS, 0> m_droneBuffers;
        std::unique_ptr<BulkBuffers<GATEWAY_SLOTS, 2>> m_gatewayBuffers;
        std::unique_ptr<BulkBuffers<GROUND_SLOTS, 2>> m_groundBuffers;
        std::unique_ptr<BulkLane> m_droneLane;
        std::unique_ptr<BulkLane> m_gatewayLane;
        std::unique_ptr<BulkLane> m_groundLane;
    };

    TEST_F(BulkLaneTest, CarriesABlockToTheGroundThroughTheGateway)
    {
        advance(500ms);

        ASSERT_TRUE(fill(100));
        advance(20ms);

        ASSERT_EQ(m_received.numbers.size(), 1U);
        EXPECT_EQ(m_received.lastOrigin, DRONE_ID);
        EXPECT_EQ(m_received.lastSize, 100U);
        EXPECT_FALSE(m_received.isDamaged);
    }

    TEST_F(BulkLaneTest, GivesTheBlocksInOrderWhenNoneIsLost)
    {
        advance(500ms);

        fillAll(500);

        ASSERT_EQ(m_received.numbers.size(), 500U);
        EXPECT_TRUE(std::ranges::is_sorted(m_received.numbers));
        expectAllOnce();
        EXPECT_EQ(m_droneLane->held(), 0U);
        EXPECT_EQ(m_gatewayLane->held(), 0U);
        EXPECT_EQ(m_droneLane->counters().resent, 0U);
    }

    TEST_F(BulkLaneTest, SendsAgainWhatIsLostOnEitherHop)
    {
        advance(500ms);
        m_droneLink.loseEvery(7);
        m_gatewayDroneSide.loseEvery(5);
        m_gatewayGroundSide.loseEvery(9);
        m_groundLink.loseEvery(4);

        fillAll(1000);

        expectAllOnce();
        EXPECT_GT(m_droneLane->counters().resent, 0U);
        EXPECT_GT(m_gatewayLane->counters().resent, 0U);
        EXPECT_EQ(m_droneLane->held(), 0U);
        EXPECT_EQ(m_gatewayLane->held(), 0U);
    }

    TEST_F(BulkLaneTest, StaysInTheWindowOfTheGroundWhileABlockIsLostAgainAndAgain)
    {
        advance(500ms);
        fillAll(20);
        // Sent again after its retry time at the latest, it is lost while more than BULK_WINDOW
        // blocks come after it.
        m_gatewayGroundSide.loseBlock(m_filled, 25);

        while (m_filled < 20 + BULK_WINDOW + 20)
        {
            ASSERT_TRUE(fill());
            advance(TICK_PERIOD);
        }
        advance(1s);

        EXPECT_EQ(m_gatewayGroundSide.timesToLose(), 0U);
        expectAllOnce();
        EXPECT_EQ(m_groundLane->counters().duplicates, 0U);
        EXPECT_EQ(m_gatewayLane->counters().letGo, 0U);
        EXPECT_EQ(m_gatewayLane->held(), 0U);
    }

    TEST_F(BulkLaneTest, SendsTheBlocksOfAnotherStartWhenTheWindowOfOneIsFull)
    {
        advance(500ms);
        fillAll(20);
        m_gatewayGroundSide.loseBlock(m_filled, 1000);
        while (m_filled < 20 + BULK_WINDOW + 5)
        {
            ASSERT_TRUE(fill());
            advance(TICK_PERIOD);
        }
        ASSERT_EQ(m_received.numbers.size(), 20 + BULK_WINDOW - 1);

        GiveFirstBlockOfAnotherNode(m_droneLink, GROUND_ADDRESS);
        advance(TICK_PERIOD);

        EXPECT_EQ(m_received.numbers.size(), 20 + BULK_WINDOW);
        EXPECT_EQ(m_received.lastOrigin, OTHER_ID);
    }

    TEST_F(BulkLaneTest, DropsADamagedBlockWhichComesAgain)
    {
        advance(500ms);
        m_droneLink.damageEvery(6);

        fillAll(300);

        expectAllOnce();
        EXPECT_GT(m_gatewayLane->counters().droppedCrc, 0U);
    }

    TEST_F(BulkLaneTest, KeepsTheBlocksUntilAGroundIsHeard)
    {
        m_ground.link().setDown(true);
        advance(500ms);

        while (fill())
        {
        }
        advance(100ms);
        EXPECT_EQ(m_filled, DRONE_SLOTS);
        EXPECT_TRUE(m_received.numbers.empty());

        m_ground.link().setDown(false);
        advance(3s);

        expectAllOnce();
        EXPECT_EQ(m_droneLane->held(), 0U);
    }

    TEST_F(BulkLaneTest, HoldsTheDroneBackWhileTheGatewayIsFull)
    {
        advance(500ms);
        m_gatewayGroundSide.setRefusing(true);

        for (int i = 0; i < 200; ++i)
        {
            (void)fill();
            advance(10ms);
        }
        // Both lanes are full, and no block is lost.
        EXPECT_EQ(m_filled, DRONE_SLOTS + GATEWAY_SLOTS);
        EXPECT_FALSE(fill());

        m_gatewayGroundSide.setRefusing(false);
        advance(1s);

        expectAllOnce();
        EXPECT_EQ(m_droneLane->held(), 0U);
    }

    TEST_F(BulkLaneTest, PassesOnWithoutAcknowledgementsWhenTheGatewayIsFull)
    {
        advance(500ms);
        fillAll(20);
        ASSERT_TRUE(fill());
        advance(50ms);
        // The blocks reach the ground, its acknowledgements reach no one.
        m_groundLink.setDown(true);

        ASSERT_TRUE(fillFast());
        EXPECT_GT(m_gatewayLane->counters().letGo, 0U);

        m_groundLink.setDown(false);
        advance(1s);

        expectAllOnce();
        EXPECT_EQ(m_gatewayLane->held(), 0U);
    }

    TEST_F(BulkLaneTest, TellsTheBlocksLetGoThatWereLost)
    {
        advance(500ms);
        fillAll(20);
        ASSERT_TRUE(fill());
        advance(50ms);
        m_groundLink.setDown(true);
        m_gatewayGroundSide.setDown(true);
        ASSERT_TRUE(fillFast());
        m_groundLink.setDown(false);
        m_gatewayGroundSide.setDown(false);
        advance(1s);

        const std::uint32_t letGo = m_gatewayLane->counters().letGo;
        EXPECT_GT(letGo, 0U);
        EXPECT_EQ(m_received.missing, letGo);
        EXPECT_EQ(m_received.numbers.size(), m_filled - letGo);
        EXPECT_FALSE(m_received.isDamaged);
    }

    TEST_F(BulkLaneTest, KeepsWhatItSentWhenTheLinkIsCut)
    {
        advance(500ms);
        fillAll(20);
        m_groundLink.setDown(true);
        m_gatewayGroundSide.setDown(true);

        // A light load: the gateway fills long after the last acknowledgement, then the drone does.
        std::size_t held = 0;
        while (fill())
        {
            ++held;
            advance(20ms);
        }
        EXPECT_EQ(held, GATEWAY_SLOTS + DRONE_SLOTS);
        EXPECT_EQ(m_gatewayLane->counters().letGo, 0U);

        m_groundLink.setDown(false);
        m_gatewayGroundSide.setDown(false);
        advance(1s);

        expectAllOnce();
    }

    TEST_F(BulkLaneTest, TellsTheBlocksAGatewayRestartedWith)
    {
        advance(500ms);
        fillAll(20);
        m_gatewayGroundSide.setRefusing(true);
        for (int i = 0; i < 10; ++i)
        {
            ASSERT_TRUE(fill());
            advance(10ms);
        }
        advance(50ms);
        // Acknowledged to the drone, not sent to the ground: gone with the gateway.
        ASSERT_EQ(m_droneLane->held(), 0U);
        ASSERT_EQ(m_gatewayLane->held(), 10U);
        makeGateway();
        m_gatewayGroundSide.setRefusing(false);

        fillAll(50);

        EXPECT_EQ(m_received.numbers.size(), 40U);
        EXPECT_EQ(m_received.missing, 10U);
    }

    TEST_F(BulkLaneTest, KeepsTheBlocksUntilTheGroundGivesThemToItsOwner)
    {
        advance(500ms);
        makeGround();
        for (int i = 0; i < 20; ++i)
        {
            ASSERT_TRUE(fill());
            advance(TICK_PERIOD);
        }
        EXPECT_EQ(m_groundLane->counters().received, 0U);
        EXPECT_GT(m_groundLane->counters().noPlace, 0U);

        m_groundLane->deliverTo<&Ground::take>(m_received);
        advance(1s);

        expectAllOnce();
        EXPECT_EQ(m_gatewayLane->held(), 0U);
    }

    TEST_F(BulkLaneTest, CountsABlockWithNoStreamAsWithNoPlace)
    {
        // The lane of the drone holds no stream: it only sends.
        GiveFirstBlockOfAnotherNode(m_gatewayDroneSide, DRONE_ADDRESS);
        advance(TICK_PERIOD);

        EXPECT_EQ(m_droneLane->counters().noPlace, 1U);
        EXPECT_EQ(m_droneLane->counters().droppedCrc, 0U);
        EXPECT_EQ(m_droneLane->held(), 0U);
    }

    TEST_F(BulkLaneTest, AcknowledgesABlockPastItsWindowAndCountsItAsWithNoPlace)
    {
        advance(500ms);
        // The first block of a stream is acknowledged for the room it has not told yet.
        GiveBlockOfAnotherNode(m_droneLink, GROUND_ADDRESS, 0, 0);
        advance(TICK_PERIOD);
        ASSERT_EQ(m_gatewayDroneSide.acksSent(), 1U);

        // No sender that keeps BULK_WINDOW sends it: the oldest it holds is BULK_WINDOW behind.
        GiveBlockOfAnotherNode(m_droneLink,
                               GROUND_ADDRESS,
                               BULK_WINDOW + 1,
                               static_cast<std::uint8_t>(BULK_WINDOW));
        advance(TICK_PERIOD);

        EXPECT_EQ(m_gatewayLane->counters().noPlace, 1U);
        EXPECT_EQ(m_gatewayLane->counters().received, 1U);
        EXPECT_EQ(m_gatewayLane->counters().duplicates, 0U);
        EXPECT_EQ(m_gatewayLane->held(), 0U);
        EXPECT_EQ(m_gatewayDroneSide.acksSent(), 2U);
    }

    TEST_F(BulkLaneTest, TellsTheOwnerWhatABlockThatIsNotNewGivesUp)
    {
        advance(500ms);
        // 3 and 4 are missing, and 5 came.
        GiveBlockOfAnotherNode(m_gatewayGroundSide, GROUND_ADDRESS, 2, 0);
        GiveBlockOfAnotherNode(m_gatewayGroundSide, GROUND_ADDRESS, 5, 2);
        advance(TICK_PERIOD);

        // 5 comes again, its acknowledgement lost, from a relay that let go of 3 and 4.
        GiveBlockOfAnotherNode(m_gatewayGroundSide, GROUND_ADDRESS, 5, 0);
        advance(TICK_PERIOD);
        EXPECT_EQ(m_groundLane->counters().duplicates, 1U);
        EXPECT_EQ(m_groundLane->counters().missing, 2U);

        GiveBlockOfAnotherNode(m_gatewayGroundSide, GROUND_ADDRESS, 6, 0);
        GiveBlockOfAnotherNode(m_gatewayGroundSide, GROUND_ADDRESS, 7, 0);
        advance(TICK_PERIOD);

        EXPECT_EQ(m_received.numbers.size(), 4U);
        EXPECT_EQ(m_received.missing, 2U);
        EXPECT_EQ(m_groundLane->counters().missing, 2U);
    }

    TEST_F(BulkLaneTest, GivesASlotSealedEmptyBack)
    {
        advance(500ms);

        ASSERT_FALSE(m_droneLane->open().empty());
        m_droneLane->seal(0);
        advance(20ms);

        EXPECT_EQ(m_droneLane->held(), 0U);
        EXPECT_TRUE(m_received.numbers.empty());
    }

    /**
     * A node with two links that sends blocks, its route to the ground over the second one: the
     * first leads nowhere.
     */
    class TwoLinksTest : public BulkLaneTest
    {
      protected:
        /** Join the second link of the node to the ground, start it, and let them meet. */
        void join(TestNode<2> &node)
        {
            MemoryLink::Connect(node.link(1), m_ground.link());
            BulkMemoryLink::Connect(node.bulkLink(1), m_groundLink);
            ASSERT_TRUE(node.start());
            settleAlso(node.thread);
            advance(500ms);
        }

        static void SendOneBlock(BulkLane &lane)
        {
            const std::span<std::uint8_t> place = lane.open();
            ASSERT_FALSE(place.empty());
            std::ranges::fill(place.first(sizeof(std::uint32_t)), std::uint8_t{0});
            lane.seal(sizeof(std::uint32_t));
        }

        static constexpr NodeIdentity SELF{
            .id = TWO_LINKS_ID, .type = NodeType::FLIGHT_CONTROLLER, .start = EXTRA_START};
    };

    TEST_F(TwoLinksTest, SendsABlockAgainAfterTheRetryTimeOfTheLinkOfItsRoute)
    {
        TestNode<2> node{m_clocks,
                         m_time,
                         SELF,
                         {{{.address = SPARE_ADDRESS, .bulkRetry = 30ms},
                           {.address = TWO_LINKS_ADDRESS, .bulkRetry = 200ms}}}};
        BulkBuffers<DRONE_SLOTS, 0> buffers;
        BulkLane lane{node.manager, buffers.storage()};
        join(node);
        node.bulkLink(1).setDown(true);

        SendOneBlock(lane);
        advance(150ms);
        EXPECT_EQ(node.bulkLink(1).blocksSent(), 1U);
        advance(100ms);
        EXPECT_EQ(node.bulkLink(1).blocksSent(), 2U);
    }

    TEST_F(TwoLinksTest, PassesByALinkWithNoBulkSide)
    {
        TestNode<2> node{
            m_clocks,
            m_time,
            SELF,
            {{{.address = SPARE_ADDRESS, .hasBulk = false}, {.address = TWO_LINKS_ADDRESS}}}};
        BulkBuffers<DRONE_SLOTS, 0> buffers;
        BulkLane lane{node.manager, buffers.storage()};
        join(node);

        SendOneBlock(lane);
        advance(20ms);

        EXPECT_EQ(m_received.numbers.size(), 1U);
        EXPECT_EQ(lane.held(), 0U);
    }

    TEST_F(TwoLinksTest, KeepsItsBlocksWhenTheLinkOfItsRouteHasNoBulkSide)
    {
        TestNode<2> node{
            m_clocks,
            m_time,
            SELF,
            {{{.address = SPARE_ADDRESS}, {.address = TWO_LINKS_ADDRESS, .hasBulk = false}}}};
        BulkBuffers<DRONE_SLOTS, 0> buffers;
        BulkLane lane{node.manager, buffers.storage()};
        join(node);

        SendOneBlock(lane);
        advance(500ms);

        EXPECT_EQ(node.bulkLink(0).blocksSent(), 0U);
        EXPECT_EQ(node.bulkLink(1).blocksSent(), 0U);
        EXPECT_EQ(lane.held(), 1U);
    }

    TEST_F(BulkLaneTest, KeepsTheLinksOfTheFirstLaneWhenASecondOneGoes)
    {
        advance(500ms);
        {
            BulkBuffers<DRONE_SLOTS, 0> buffers;
            const BulkLane refused{m_drone.manager, buffers.storage()};
        }

        // The acknowledgement comes to the drone by the listener of its first lane.
        ASSERT_TRUE(fill());
        advance(20ms);

        EXPECT_EQ(m_received.numbers.size(), 1U);
        EXPECT_EQ(m_droneLane->held(), 0U);
    }

    // NOLINTEND(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers)

} // namespace
} // namespace quadrille::datalink
