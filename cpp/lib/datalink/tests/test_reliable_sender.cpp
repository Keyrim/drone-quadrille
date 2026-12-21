#include "datalink_fixture.hpp"
#include "memory_link.hpp"

#include "datalink.pb.h"
#include "datalink/constants/datalink_constants.hpp"
#include "datalink/models/destination.hpp"
#include "datalink/models/envelope.hpp"
#include "datalink/models/reliable_counters.hpp"
#include "datalink/models/reliable_receive_state.hpp"
#include "datalink/models/reliable_receiver_buffers.hpp"
#include "datalink/models/reliable_sender_buffers.hpp"
#include "datalink/services/datalink_manager.hpp"
#include "datalink/services/reliable_receiver.hpp"
#include "datalink/services/reliable_sender.hpp"
#include "datalink/services/reliable_sender_base.hpp"
#include "datalink/types/link_kind.hpp"
#include "datalink/types/neighbour.hpp"
#include "datalink/types/node_id.hpp"
#include "datalink/types/node_type.hpp"
#include "datalink/types/take_result.hpp"
#include "datalink/utilities/envelope_codec.hpp"
#include "test_messages.pb.h"

#include <act_os/clock.hpp>

#include <gtest/gtest.h>
#include <pb.h>
#include <pb_encode.h>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <numeric>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace quadrille::datalink
{
namespace
{

    using namespace std::chrono_literals;

    constexpr NodeId UNKNOWN_ID = 0x99;
    constexpr NodeId STRANGER_ID = 0xE1;
    constexpr NodeId SMALL_GROUND_ID = 0xB3;
    constexpr Neighbour STRANGER_ADDRESS = 7;
    /** @brief The start number of a node a test makes by hand: held by no node of the fixture */
    constexpr std::uint32_t STRANGER_START = 0xE00;
    constexpr std::uint32_t SECOND_START = 2;
    constexpr std::uint32_t VALUE = 7;
    constexpr std::size_t VALUES = 10;
    constexpr std::size_t HELD = 3;
    constexpr std::size_t SLOTS = 4;
    constexpr std::size_t LINK_DOWN_SENDS = 100;
    constexpr std::size_t LINK_DOWN_SLOTS = 128;
    constexpr std::size_t LINK_DOWN_FROM = 30; ///< The sends before the hop goes down
    constexpr std::size_t LINK_DOWN_TO = 70;   ///< The sends before it comes back up
    constexpr act::os::Clock::duration LINK_DOWN_FOR = 2s;
    // From the hop back up to the last record received; the records held drain into the window
    // of the first hop at once.
    constexpr act::os::Clock::duration LINK_DOWN_DRAIN_BOUND = 15s;
    constexpr std::size_t START_BYTES = 4;
    constexpr unsigned BYTE_BITS = 8;

    /** @brief A message of the tests sent through the reliable delivery */
    datalink_test_TestGround ground(std::uint32_t value)
    {
        datalink_test_TestGround message = datalink_test_TestGround_init_zero;
        message.value = value;
        return message;
    }

    /** @brief The values first to last, in order */
    std::vector<std::uint32_t> range(std::uint32_t first, std::uint32_t last)
    {
        std::vector<std::uint32_t> values(last - first + 1);
        std::iota(values.begin(), values.end(), first);
        return values;
    }

    /** @brief The values, sorted */
    std::vector<std::uint32_t> sorted(std::vector<std::uint32_t> values)
    {
        std::ranges::sort(values);
        return values;
    }

    /** @brief Count the lines of a sink that hold a text */
    std::size_t countLines(const std::vector<std::string> &lines, std::string_view text)
    {
        return static_cast<std::size_t>(
            std::ranges::count_if(lines, [text](const std::string &line) {
                return line.find(text) != std::string::npos;
            }));
    }

    /**
     * @brief A HELLO of the version of datalink, as a neighbour that starts sends it
     * @param start Its start number: one node, one start, held by no node of the fixture
     */
    std::vector<std::uint8_t> hello(std::uint32_t start)
    {
        std::vector<std::uint8_t> block{static_cast<std::uint8_t>(LinkKind::HELLO),
                                        PROTOCOL_VERSION};
        for (std::size_t i = START_BYTES; i > 0; --i)
        {
            block.push_back(static_cast<std::uint8_t>(start >> ((i - 1) * BYTE_BITS)));
        }
        return block;
    }

    /** @brief The DATA_NO_ACK of the announcement of a flight controller, of start FIRST_START */
    std::vector<std::uint8_t> announcementOf(NodeId node)
    {
        datalink_Announcement announcement = datalink_Announcement_init_zero;
        announcement.type = datalink_NodeType_FLIGHT_CONTROLLER;
        announcement.start = DatalinkFixture::FIRST_START;
        std::array<std::uint8_t, PAYLOAD_SIZE> payload{};
        pb_ostream_t stream = pb_ostream_from_buffer(payload.data(), payload.size());
        EXPECT_TRUE(pb_encode(&stream, datalink_Announcement_fields, &announcement));

        Envelope envelope;
        envelope.source = node;
        envelope.destination = Destination::ToNode(0);
        envelope.messageId = ANNOUNCEMENT_ID;
        std::ranges::copy(std::span(payload).first(stream.bytes_written), envelope.payload.begin());
        envelope.payloadSize = stream.bytes_written;

        std::vector<std::uint8_t> block(BLOCK_SIZE);
        block.front() = static_cast<std::uint8_t>(LinkKind::DATA_NO_ACK);
        const std::size_t size = codec::encodeEnvelope(envelope, std::span(block).subspan(1));
        EXPECT_GT(size, 0U);
        block.resize(1 + size);
        return block;
    }

    /**
     * @brief Writes down the TestGround its receiver takes
     * @note The receiver is linked in the manager given, with the streams given.
     */
    class GroundReceived
    {
      public:
        GroundReceived(DatalinkManager &manager, std::span<ReliableReceiveState> streams)
            : receiver(manager.receiveReliable<datalink_test_TestGround, &GroundReceived::onRecord>(
                  *this, streams))
        {
        }

        // Written by the receiver, even on a const recorder.
        mutable std::size_t calls{0};              ///< The calls of the method
        mutable std::vector<std::uint32_t> values; ///< The values of the records taken, in order
        mutable std::vector<NodeId> sources;       ///< The sources of the records taken, in order

      private:
        TakeResult onRecord(NodeId source, const datalink_test_TestGround &message)
        {
            ++calls;
            values.push_back(message.value);
            sources.push_back(source);
            return TakeResult::OK;
        }

      public:
        ReliableReceiver receiver; ///< The receiver of the TestGround
    };

    /**
     * @brief Send the values first to last to a node
     * @return True when the sender kept each
     */
    bool sendValues(ReliableSender<datalink_test_TestGround> &sender,
                    NodeId destination,
                    std::uint32_t first,
                    std::uint32_t last)
    {
        bool kept = true;
        for (std::uint32_t value = first; value <= last; ++value)
        {
            kept = sender.send(destination, ground(value)) == ReliableSendResult::OK && kept;
        }
        return kept;
    }

    /** @brief Set both ends of a hop down, losing every block they send, or up */
    void setHopDown(MemoryLink &first, MemoryLink &second, bool down)
    {
        first.setDown(down);
        second.setDown(down);
    }

    /** @brief What sendEachTick() sent */
    struct Sends
    {
        std::uint32_t sent{0};  ///< The values sent, from 1
        std::size_t refused{0}; ///< The sends the sender refused
    };

    /**
     * @brief Send a value per tick to the drone, numbered after those sent so far
     * @param advance Moves the time of the nodes, settling them
     * @param sender The sender
     * @param sends What was sent so far; added to
     * @param count How many to send
     */
    template <class TAdvance>
    void sendEachTick(TAdvance advance,
                      ReliableSender<datalink_test_TestGround> &sender,
                      Sends &sends,
                      std::size_t count)
    {
        for (std::size_t i = 0; i < count; ++i)
        {
            const ReliableSendResult result =
                sender.send(DatalinkFixture::DRONE_ID, ground(++sends.sent));
            sends.refused += result == ReliableSendResult::OK ? 0 : 1;
            advance(TICK_PERIOD);
        }
    }

    /**
     * @brief Move the time until a receiver has taken a count of records, at most a bound
     * @param advance Moves the time of the nodes, settling them
     * @param received The receiver
     * @param count The records awaited
     * @param bound The longest wait
     * @return The time waited
     */
    template <class TAdvance>
    act::os::Clock::duration waitForValues(TAdvance advance,
                                           const GroundReceived &received,
                                           std::size_t count,
                                           act::os::Clock::duration bound)
    {
        act::os::Clock::duration waited{};
        while (received.values.size() < count && waited <= bound)
        {
            advance(TICK_PERIOD);
            waited += TICK_PERIOD;
        }
        return waited;
    }

    TEST_F(DatalinkFixture, TheBackendSendsToADroneByItsIdentity)
    {
        ReliableReceiverBuffers<NODES> receiverBuffers;
        const GroundReceived received{m_drone.manager, receiverBuffers.streams()};
        ReliableSenderBuffers<1, VALUES> senderBuffers;
        ReliableSender<datalink_test_TestGround> sender{m_ground.manager, senderBuffers.storage()};
        advance(ANNOUNCE_PERIOD);

        ASSERT_TRUE(sendValues(sender, DRONE_ID, 1, VALUES));
        advance(2 * RELIABLE_RETRY);

        EXPECT_EQ(received.values, range(1, VALUES));
        EXPECT_EQ(received.sources, std::vector<NodeId>(VALUES, GROUND_ID));
        EXPECT_EQ(received.calls, VALUES);
        // Each was acknowledged: every place of the sender is free again.
        EXPECT_TRUE(sendValues(sender, DRONE_ID, 1, VALUES));
        // The acknowledgements went to the sender, not to the ground code.
        EXPECT_EQ(m_ground.manager.counters().notTaken, 0U);
        EXPECT_EQ(sender.counters().refusedFull, 0U);
    }

    TEST_F(DatalinkFixture, ALinkDownForAFewSecondsLosesNoRecordTowardsADrone)
    {
        connectThroughGateway();
        ReliableReceiverBuffers<NODES> receiverBuffers;
        const GroundReceived received{m_drone.manager, receiverBuffers.streams()};
        ReliableSenderBuffers<1, LINK_DOWN_SLOTS> senderBuffers;
        ReliableSender<datalink_test_TestGround> sender{m_ground.manager, senderBuffers.storage()};
        advance(2 * ANNOUNCE_PERIOD);
        ASSERT_EQ(m_ground.manager.typeOf(DRONE_ID), NodeType::FLIGHT_CONTROLLER);

        const auto advanceBy = [this](act::os::Clock::duration duration) { advance(duration); };
        Sends sends;
        sendEachTick(advanceBy, sender, sends, LINK_DOWN_FROM);
        setHopDown(m_gateway.link(1), m_ground.link(), true);
        sendEachTick(advanceBy, sender, sends, LINK_DOWN_TO - LINK_DOWN_FROM);
        // The rest of the cut, with no send.
        advance(LINK_DOWN_FOR - static_cast<int>(LINK_DOWN_TO - LINK_DOWN_FROM) * TICK_PERIOD);
        setHopDown(m_gateway.link(1), m_ground.link(), false);
        sendEachTick(advanceBy, sender, sends, LINK_DOWN_SENDS - LINK_DOWN_TO);
        const act::os::Clock::duration drained =
            waitForValues(advanceBy, received, LINK_DOWN_SENDS, LINK_DOWN_DRAIN_BOUND);
        advance(2 * RELIABLE_RETRY);

        EXPECT_EQ(sends.refused, 0U);
        EXPECT_LE(drained, LINK_DOWN_DRAIN_BOUND);
        // Each value once: the method takes every record it is given.
        EXPECT_EQ(sorted(received.values), range(1, LINK_DOWN_SENDS));
        EXPECT_EQ(sender.counters().refusedFull, 0U);
    }

    TEST_F(DatalinkFixture, ASendToANodeNotInTheTableIsRefused)
    {
        ReliableSenderBuffers<1, SLOTS> senderBuffers;
        ReliableSender<datalink_test_TestGround> sender{m_ground.manager, senderBuffers.storage()};
        advance(ANNOUNCE_PERIOD);

        EXPECT_EQ(sender.send(UNKNOWN_ID, ground(VALUE)), ReliableSendResult::UNKNOWN_NODE);

        const ReliableCounters counters = sender.counters();
        EXPECT_EQ(counters.refusedUnknownNode, 1U);
        EXPECT_EQ(counters.refusedNoStream, 0U);
        // No stream was taken for it: the drone gets one.
        EXPECT_EQ(sender.send(DRONE_ID, ground(VALUE)), ReliableSendResult::OK);
    }

    TEST_F(DatalinkFixture, ASendToANodeLostButKnownIsKeptAndDeliveredWhenHeardAgain)
    {
        ReliableReceiverBuffers<NODES> receiverBuffers;
        const GroundReceived received{m_drone.manager, receiverBuffers.streams()};
        ReliableSenderBuffers<1, SLOTS> senderBuffers;
        ReliableSender<datalink_test_TestGround> sender{m_ground.manager, senderBuffers.storage()};
        advance(ANNOUNCE_PERIOD);

        // The drone sends nothing: the ground loses it, and keeps it in its table.
        m_drone.link().setDown(true);
        advance(LOST_AFTER + ANNOUNCE_PERIOD);
        ASSERT_EQ(m_ground.manager.typeOf(DRONE_ID), NodeType::FLIGHT_CONTROLLER);
        ASSERT_TRUE(sendValues(sender, DRONE_ID, 1, HELD));
        advance(2 * RELIABLE_RETRY);
        EXPECT_TRUE(received.values.empty());

        m_drone.link().setDown(false);
        advance(2 * ANNOUNCE_PERIOD + RELIABLE_RETRY);

        EXPECT_EQ(received.values, range(1, HELD));
        EXPECT_EQ(received.calls, HELD);
    }

    TEST_F(DatalinkFixture, ASendToANewDestinationWithNoFreeStreamIsRefused)
    {
        connectThroughGateway();
        ReliableSenderBuffers<1, SLOTS> senderBuffers;
        ReliableSender<datalink_test_TestGround> sender{m_ground.manager, senderBuffers.storage()};
        advance(2 * ANNOUNCE_PERIOD);
        ASSERT_EQ(m_ground.manager.typeOf(GATEWAY_ID), NodeType::GATEWAY);

        ASSERT_EQ(sender.send(DRONE_ID, ground(VALUE)), ReliableSendResult::OK);
        EXPECT_EQ(sender.send(GATEWAY_ID, ground(VALUE)), ReliableSendResult::NO_STREAM);

        const ReliableCounters counters = sender.counters();
        EXPECT_EQ(counters.refusedNoStream, 1U);
        EXPECT_EQ(counters.refusedUnknownNode, 0U);
        // The stream of the drone goes on.
        EXPECT_EQ(sender.send(DRONE_ID, ground(VALUE)), ReliableSendResult::OK);
    }

    TEST_F(DatalinkFixture, ATargetForgottenFreesItsStreamAndCountsItsRecords)
    {
        // A backend of a table of one place, whose sender has one stream, joined to the drone.
        TestNode<1, 1, RELAY_RECEIVED> smallGround{
            m_clocks,
            m_time,
            {.id = SMALL_GROUND_ID, .type = NodeType::BACKEND, .start = EXTRA_START},
            {{{.address = GROUND_ADDRESS}}}};
        ASSERT_TRUE(smallGround.start());
        MemoryLink::Connect(m_drone.link(), smallGround.link());
        settleAlso(smallGround.thread);
        ReliableSenderBuffers<1, SLOTS> senderBuffers;
        ReliableSender<datalink_test_TestGround> sender{smallGround.manager,
                                                        senderBuffers.storage()};
        advance(ANNOUNCE_PERIOD);

        // The drone lost, records kept for it.
        m_drone.link().setDown(true);
        advance(LOST_AFTER + ANNOUNCE_PERIOD);
        ASSERT_TRUE(sendValues(sender, DRONE_ID, 1, HELD));

        // A new node takes the place of the drone in the table: the drone is forgotten.
        smallGround.link().inject(STRANGER_ADDRESS, hello(STRANGER_START));
        smallGround.link().inject(STRANGER_ADDRESS, announcementOf(STRANGER_ID));
        settle();
        ASSERT_FALSE(smallGround.manager.typeOf(DRONE_ID).has_value());

        EXPECT_EQ(sender.counters().droppedForgotten, HELD);
        // The stream is free for another destination.
        EXPECT_EQ(sender.send(STRANGER_ID, ground(VALUE)), ReliableSendResult::OK);
        EXPECT_EQ(sender.counters().refusedNoStream, 0U);
        smallGround.manager.stop();
    }

    TEST_F(DatalinkFixture, AStreamOpenedAgainForADestinationThatKeptItsOldStreamIsDelivered)
    {
        // A backend of a table of one place, whose sender has one stream, joined to the drone.
        TestNode<1, 1, RELAY_RECEIVED> smallGround{
            m_clocks,
            m_time,
            {.id = SMALL_GROUND_ID, .type = NodeType::BACKEND, .start = EXTRA_START},
            {{{.address = GROUND_ADDRESS}}}};
        ASSERT_TRUE(smallGround.start());
        MemoryLink::Connect(m_drone.link(), smallGround.link());
        settleAlso(smallGround.thread);
        ReliableReceiverBuffers<NODES> receiverBuffers;
        const GroundReceived received{m_drone.manager, receiverBuffers.streams()};
        ReliableSenderBuffers<1, SLOTS> senderBuffers;
        ReliableSender<datalink_test_TestGround> sender{smallGround.manager,
                                                        senderBuffers.storage()};
        advance(ANNOUNCE_PERIOD);
        ASSERT_TRUE(sendValues(sender, DRONE_ID, 1, HELD));
        advance(RELIABLE_RETRY);
        ASSERT_EQ(received.values, range(1, HELD));

        // The ground forgets the drone for a new node; the drone keeps the ground, and its stream.
        m_drone.link().setDown(true);
        advance(LOST_AFTER + ANNOUNCE_PERIOD);
        smallGround.link().inject(STRANGER_ADDRESS, hello(STRANGER_START));
        smallGround.link().inject(STRANGER_ADDRESS, announcementOf(STRANGER_ID));
        settle();
        ASSERT_FALSE(smallGround.manager.typeOf(DRONE_ID).has_value());
        ASSERT_EQ(m_drone.manager.typeOf(SMALL_GROUND_ID), NodeType::BACKEND);

        // The drone takes the place of the stranger, lost, and gets a new stream.
        m_drone.link().setDown(false);
        advance(LOST_AFTER + 2 * ANNOUNCE_PERIOD);
        ASSERT_EQ(smallGround.manager.typeOf(DRONE_ID), NodeType::FLIGHT_CONTROLLER);
        ASSERT_TRUE(sendValues(sender, DRONE_ID, HELD + 1, 2 * HELD));
        advance(2 * RELIABLE_RETRY);
        smallGround.manager.stop();

        EXPECT_EQ(received.values, range(1, 2 * HELD));
        EXPECT_EQ(received.calls, 2 * HELD);
        EXPECT_EQ(sender.counters().droppedForgotten, 0U);
    }

    TEST_F(DatalinkFixture, ATargetRestartedWithTheSameIdentityGetsEveryRecordHeld)
    {
        // Behind a relay, the ground learns the restart from the new start number of the
        // announcement of the drone, with no loss before: the drone is told lost, then appeared.
        connectThroughGateway();
        ReliableReceiverBuffers<NODES> oldBuffers;
        const GroundReceived oldReceived{m_drone.manager, oldBuffers.streams()};
        ReliableSenderBuffers<1, SLOTS> senderBuffers;
        ReliableSender<datalink_test_TestGround> sender{m_ground.manager, senderBuffers.storage()};
        advance(2 * ANNOUNCE_PERIOD);
        ASSERT_TRUE(sendValues(sender, DRONE_ID, 1, HELD));
        advance(RELIABLE_RETRY);
        ASSERT_EQ(oldReceived.values, range(1, HELD));

        // The drone stops; the records sent then are held for it.
        m_drone.manager.stop();
        ASSERT_TRUE(sendValues(sender, DRONE_ID, HELD + 1, 2 * HELD));
        advance(TICK_PERIOD);

        DroneNode newDrone{
            m_clocks,
            m_time,
            {.id = DRONE_ID, .type = NodeType::FLIGHT_CONTROLLER, .start = SECOND_START},
            {{{.address = DRONE_ADDRESS}}}};
        MemoryLink::Connect(newDrone.link(), m_gateway.link(0));
        ASSERT_TRUE(newDrone.start());
        ReliableReceiverBuffers<NODES> newBuffers;
        const GroundReceived newReceived{newDrone.manager, newBuffers.streams()};
        settleAlso(newDrone.thread);
        // The records go again when the drone appears; the drone drops them while it has not heard
        // the ground yet, and takes them when they come again, after RELIABLE_RETRY.
        advance(2 * RELIABLE_RETRY);
        newDrone.manager.stop();

        EXPECT_EQ(countLines(m_ground.sink.lines,
                             " INFO datalink: node restarted: flight-controller 00000000000000d1"),
                  1U);
        EXPECT_EQ(countLines(m_ground.sink.lines, "node lost"), 0U);
        EXPECT_EQ(sorted(newReceived.values), range(HELD + 1, 2 * HELD));
        EXPECT_EQ(newReceived.calls, HELD);
        EXPECT_EQ(oldReceived.values, range(1, HELD));
        EXPECT_EQ(sender.counters().droppedForgotten, 0U);
    }

    TEST_F(DatalinkFixture, ASecondSenderOfATypeAnswersNotLinked)
    {
        ReliableReceiverBuffers<NODES> receiverBuffers;
        const GroundReceived received{m_drone.manager, receiverBuffers.streams()};
        ReliableSenderBuffers<1, SLOTS> firstBuffers;
        ReliableSender<datalink_test_TestGround> first{m_ground.manager, firstBuffers.storage()};
        ReliableSenderBuffers<1, SLOTS> secondBuffers;
        ReliableSender<datalink_test_TestGround> second{m_ground.manager, secondBuffers.storage()};
        advance(ANNOUNCE_PERIOD);

        EXPECT_TRUE(first.isLinked());
        EXPECT_FALSE(second.isLinked());
        EXPECT_EQ(second.send(DRONE_ID, ground(VALUE + 1)), ReliableSendResult::NOT_LINKED);
        ASSERT_EQ(first.send(DRONE_ID, ground(VALUE)), ReliableSendResult::OK);
        advance(RELIABLE_RETRY);

        EXPECT_EQ(received.values, (std::vector<std::uint32_t>{VALUE}));
        EXPECT_EQ(countLines(m_ground.sink.lines,
                             " ERROR datalink: service of kind 0 and message 103 already linked: "
                             "the new service is never called"),
                  1U);
    }

} // namespace
} // namespace quadrille::datalink
