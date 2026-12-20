#include "datalink_fixture.hpp"
#include "memory_link.hpp"
#include "recording_service.hpp"

#include "datalink.pb.h"
#include "datalink/constants/datalink_constants.hpp"
#include "datalink/models/destination.hpp"
#include "datalink/models/envelope.hpp"
#include "datalink/models/reliable_receive_state.hpp"
#include "datalink/models/reliable_receiver_buffers.hpp"
#include "datalink/models/reliable_sender_buffers.hpp"
#include "datalink/models/service_claim.hpp"
#include "datalink/services/datalink_manager.hpp"
#include "datalink/services/one_of_type_sender.hpp"
#include "datalink/services/reliable_receiver.hpp"
#include "datalink/services/reliable_sender_base.hpp"
#include "datalink/types/link_kind.hpp"
#include "datalink/types/neighbour.hpp"
#include "datalink/types/node_id.hpp"
#include "datalink/types/node_type.hpp"
#include "datalink/types/take_result.hpp"
#include "datalink/utilities/envelope_codec.hpp"
#include "test_messages.pb.h"

#include <gtest/gtest.h>
#include <pb.h>
#include <pb_decode.h>
#include <pb_encode.h>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace quadrille::datalink
{
namespace
{

    constexpr std::uint32_t VALUE = 7;
    constexpr std::size_t VALUES = 5;
    constexpr NodeId STRANGER_ID = 0xE1;
    constexpr NodeId SMALL_GROUND_ID = 0xB3;
    constexpr Neighbour STRANGER_ADDRESS = 7;
    /** @brief The start number of a node a test makes by hand: held by no node of the fixture */
    constexpr std::uint32_t STRANGER_START = 0xE00;
    constexpr std::size_t START_BYTES = 4;
    constexpr unsigned BYTE_BITS = 8;
    constexpr std::uint8_t NOT_A_MESSAGE = 0xFF;
    constexpr std::uint32_t TEST_GROUND_ID =
        nanopb::MessageDescriptor<datalink_test_TestGround>::msgid();

    /** @brief A message of the tests sent through the reliable delivery */
    datalink_test_TestGround ground(std::uint32_t value)
    {
        datalink_test_TestGround message = datalink_test_TestGround_init_zero;
        message.value = value;
        return message;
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

    /** @brief The DATA_NO_ACK of an envelope of a node to the node `to`, its payload given */
    std::vector<std::uint8_t> dataNoAckOf(NodeId source,
                                          NodeId to,
                                          std::uint32_t messageId,
                                          std::span<const std::uint8_t> payload)
    {
        Envelope envelope;
        envelope.source = source;
        envelope.destination = Destination::ToNode(to);
        envelope.messageId = messageId;
        std::ranges::copy(payload, envelope.payload.begin());
        envelope.payloadSize = payload.size();

        std::vector<std::uint8_t> block(BLOCK_SIZE);
        block.front() = static_cast<std::uint8_t>(LinkKind::DATA_NO_ACK);
        const std::size_t size = codec::encodeEnvelope(envelope, std::span(block).subspan(1));
        EXPECT_GT(size, 0U);
        block.resize(1 + size);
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
        return dataNoAckOf(node,
                           0,
                           ANNOUNCEMENT_ID,
                           std::span(payload).first(stream.bytes_written));
    }

    /** @brief The DATA_NO_ACK of a reliable record of the drone to the ground, its payload given */
    std::vector<std::uint8_t> recordOf(std::uint32_t number,
                                       std::uint32_t messageId,
                                       std::span<const std::uint8_t> payload)
    {
        datalink_ReliableRecord record = datalink_ReliableRecord_init_zero;
        record.sender_start = DatalinkFixture::FIRST_START;
        record.number = number;
        record.oldest_held = 1;
        record.message_id = messageId;
        std::ranges::copy(payload, std::begin(record.payload.bytes));
        record.payload.size = static_cast<pb_size_t>(payload.size());
        std::array<std::uint8_t, PAYLOAD_SIZE> encoded{};
        pb_ostream_t stream = pb_ostream_from_buffer(encoded.data(), encoded.size());
        EXPECT_TRUE(pb_encode(&stream, datalink_ReliableRecord_fields, &record));
        return dataNoAckOf(DatalinkFixture::DRONE_ID,
                           DatalinkFixture::GROUND_ID,
                           RELIABLE_RECORD_ID,
                           std::span(encoded).first(stream.bytes_written));
    }

    /** @brief A TestGround encoded, as the payload of a record */
    std::vector<std::uint8_t> encodedGround(std::uint32_t value)
    {
        const datalink_test_TestGround message = ground(value);
        std::vector<std::uint8_t> bytes(RELIABLE_PAYLOAD_SIZE);
        pb_ostream_t stream = pb_ostream_from_buffer(bytes.data(), bytes.size());
        EXPECT_TRUE(pb_encode(&stream, datalink_test_TestGround_fields, &message));
        bytes.resize(stream.bytes_written);
        return bytes;
    }

    /**
     * @brief Writes down the TestGround its receiver takes, and answers as told
     * @note The receiver is linked in the manager given, with the streams given.
     */
    class GroundReceived
    {
      public:
        GroundReceived(DatalinkManager &manager, std::span<ReliableReceiveState> streams)
            : m_manager(manager),
              receiver(manager.receiveReliable<datalink_test_TestGround, &GroundReceived::onRecord>(
                  *this, streams))
        {
        }

        // Written by the receiver, even on a const recorder.
        mutable std::deque<TakeResult> answers;    ///< The answers of the next calls; OK once empty
        mutable std::size_t calls{0};              ///< The calls of the method
        mutable std::vector<std::uint32_t> values; ///< The values of the records taken, in order
        mutable std::vector<NodeId> sources;       ///< The sources of the records taken, in order

      private:
        TakeResult onRecord(NodeId source, const datalink_test_TestGround &message)
        {
            // The manager is used from the method: its lock is not held.
            EXPECT_TRUE(m_manager.typeOf(source).has_value());
            ++calls;
            TakeResult answer = TakeResult::OK;
            if (!answers.empty())
            {
                answer = answers.front();
                answers.pop_front();
            }
            if (answer == TakeResult::OK)
            {
                values.push_back(message.value);
                sources.push_back(source);
            }
            return answer;
        }

        DatalinkManager &m_manager;

      public:
        ReliableReceiver receiver; ///< The receiver of the TestGround
    };

    /** @brief Counts the TestLog its receiver takes */
    class LogReceived
    {
      public:
        LogReceived(DatalinkManager &manager, std::span<ReliableReceiveState> streams)
            : receiver(manager.receiveReliable<datalink_test_TestLog, &LogReceived::onRecord>(
                  *this, streams))
        {
        }

        mutable std::size_t calls{0}; ///< The calls of the method; written even on a const one

      private:
        TakeResult onRecord(NodeId /*source*/, const datalink_test_TestLog & /*message*/)
        {
            ++calls;
            return TakeResult::OK;
        }

      public:
        ReliableReceiver receiver; ///< The receiver of the TestLog
    };

    /**
     * @brief Send the values 1 to count through a sender
     * @return True when the sender kept each
     */
    bool sendValues(OneOfTypeSender<datalink_test_TestGround> &sender, std::size_t count)
    {
        bool kept = true;
        for (std::uint32_t value = 1; value <= count; ++value)
        {
            kept = sender.send(ground(value)) == ReliableSendResult::OK && kept;
        }
        return kept;
    }

    TEST_F(DatalinkFixture, AReliableRecordReachesTheMethodOnce)
    {
        ReliableReceiverBuffers<NODES> buffers;
        const GroundReceived received{m_ground.manager, buffers.streams()};
        ReliableSenderBuffers<1, VALUES> slots;
        OneOfTypeSender<datalink_test_TestGround> sender{m_drone.manager,
                                                         NodeType::BACKEND,
                                                         slots.storage()};

        ASSERT_TRUE(sendValues(sender, VALUES));
        advance(ANNOUNCE_PERIOD);
        advance(2 * RELIABLE_RETRY);

        EXPECT_TRUE(received.receiver.isLinked());
        EXPECT_EQ(received.values, (std::vector<std::uint32_t>{1, 2, 3, 4, 5}));
        EXPECT_EQ(received.sources, std::vector<NodeId>(VALUES, DRONE_ID));
        EXPECT_EQ(received.calls, VALUES);
        // Each was acknowledged: every place of the sender is free again.
        EXPECT_TRUE(sendValues(sender, VALUES));
        EXPECT_EQ(m_ground.manager.counters().notTaken, 0U);
    }

    TEST_F(DatalinkFixture, ARecordRefusedForNoRoomComesBack)
    {
        ReliableReceiverBuffers<NODES> buffers;
        GroundReceived received{m_ground.manager, buffers.streams()};
        received.answers.push_back(TakeResult::NO_ROOM);
        ReliableSenderBuffers<1, 1> slots;
        OneOfTypeSender<datalink_test_TestGround> sender{m_drone.manager,
                                                         NodeType::BACKEND,
                                                         slots.storage()};

        ASSERT_EQ(sender.send(ground(VALUE)), ReliableSendResult::OK);
        advance(ANNOUNCE_PERIOD);
        EXPECT_EQ(received.calls, 1U);
        EXPECT_TRUE(received.values.empty());
        // Not acknowledged: still held.
        EXPECT_EQ(sender.send(ground(VALUE + 1)), ReliableSendResult::FULL);

        advance(RELIABLE_RETRY + TICK_PERIOD);
        EXPECT_EQ(received.values, (std::vector<std::uint32_t>{VALUE}));

        advance(2 * RELIABLE_RETRY);
        EXPECT_EQ(received.calls, 2U);
        EXPECT_EQ(received.values, (std::vector<std::uint32_t>{VALUE}));
        EXPECT_EQ(sender.send(ground(VALUE + 1)), ReliableSendResult::OK);
    }

    TEST_F(DatalinkFixture, ARecordThatDoesNotDecodeIsCountedAndTaken)
    {
        ReliableReceiverBuffers<NODES> buffers;
        const GroundReceived received{m_ground.manager, buffers.streams()};
        // Takes the acknowledgements that reach the drone, to read them.
        const RecordingService acks{
            m_drone.manager,
            ServiceClaim{.kind = ServiceKind::RELIABLE_SENDER, .messageId = RELIABLE_ACK_ID}};
        advance(ANNOUNCE_PERIOD);
        const std::uint32_t before = m_ground.manager.counters().node.malformed;
        constexpr std::array<std::uint8_t, 3> BAD{NOT_A_MESSAGE, NOT_A_MESSAGE, NOT_A_MESSAGE};

        m_ground.link().inject(DRONE_ADDRESS, recordOf(1, TEST_GROUND_ID, BAD));
        advance(RELIABLE_ACK_PERIOD + TICK_PERIOD);

        EXPECT_EQ(m_ground.manager.counters().node.malformed, before + 1);
        EXPECT_EQ(received.calls, 0U);
        ASSERT_EQ(acks.messages, (std::vector<std::string>{"b1 3"}));
        datalink_ReliableAck ack = datalink_ReliableAck_init_zero;
        pb_istream_t stream =
            pb_istream_from_buffer(acks.payloads.front().data(), acks.payloads.front().size());
        ASSERT_TRUE(pb_decode(&stream, datalink_ReliableAck_fields, &ack));
        EXPECT_EQ(ack.sender_start, FIRST_START);
        EXPECT_EQ(ack.message_id, TEST_GROUND_ID);
        EXPECT_EQ(ack.up_to, 1U);
        EXPECT_EQ(ack.above, 0U);
    }

    TEST_F(DatalinkFixture, ARecordOfAnotherTypeIsNotTaken)
    {
        ReliableReceiverBuffers<NODES> buffers;
        const LogReceived received{m_ground.manager, buffers.streams()};
        advance(ANNOUNCE_PERIOD);
        const std::uint32_t before = m_ground.manager.counters().notTaken;

        m_ground.link().inject(DRONE_ADDRESS, recordOf(1, TEST_GROUND_ID, encodedGround(VALUE)));
        settle();

        EXPECT_EQ(m_ground.manager.counters().notTaken, before + 1);
        EXPECT_EQ(received.calls, 0U);
        EXPECT_EQ(received.receiver.counters().receiversFull, 0U);
    }

    TEST_F(DatalinkFixture, ASecondReceiverOfATypeIsRefused)
    {
        ReliableReceiverBuffers<NODES> firstBuffers;
        ReliableReceiverBuffers<NODES> secondBuffers;
        const GroundReceived first{m_ground.manager, firstBuffers.streams()};
        const GroundReceived second{m_ground.manager, secondBuffers.streams()};
        ReliableSenderBuffers<1, 1> slots;
        OneOfTypeSender<datalink_test_TestGround> sender{m_drone.manager,
                                                         NodeType::BACKEND,
                                                         slots.storage()};

        ASSERT_EQ(sender.send(ground(VALUE)), ReliableSendResult::OK);
        advance(ANNOUNCE_PERIOD);

        EXPECT_TRUE(first.receiver.isLinked());
        EXPECT_FALSE(second.receiver.isLinked());
        EXPECT_EQ(first.values, (std::vector<std::uint32_t>{VALUE}));
        EXPECT_EQ(second.calls, 0U);
        EXPECT_EQ(countLines(m_ground.sink.lines,
                             " ERROR datalink: service of kind 1 and message 103 already linked: "
                             "the new service is never called"),
                  1U);
    }

    TEST_F(DatalinkFixture, AReceiverWithNoFreeStreamDropsTheNewSenderUntilOneIsForgotten)
    {
        // A backend of a table of two places, one stream received, heard by the drone and by the
        // gateway on one shared link.
        TestNode<1, 2, RELAY_RECEIVED> smallGround{
            m_clocks,
            m_time,
            {.id = SMALL_GROUND_ID, .type = NodeType::BACKEND, .start = EXTRA_START},
            {{{.address = GROUND_ADDRESS}}}};
        ASSERT_TRUE(smallGround.start());
        ReliableReceiverBuffers<1> buffers;
        const GroundReceived received{smallGround.manager, buffers.streams()};
        MemoryLink::Join(smallGround.link(), m_drone.link());
        MemoryLink::Join(smallGround.link(), m_gateway.link(1));
        settleAlso(smallGround.thread);
        ReliableSenderBuffers<1, 1> droneSlots;
        OneOfTypeSender<datalink_test_TestGround> droneSender{m_drone.manager,
                                                              NodeType::BACKEND,
                                                              droneSlots.storage()};
        ReliableSenderBuffers<1, 1> gatewaySlots;
        OneOfTypeSender<datalink_test_TestGround> gatewaySender{m_gateway.manager,
                                                                NodeType::BACKEND,
                                                                gatewaySlots.storage()};

        // The drone takes the only stream.
        ASSERT_EQ(droneSender.send(ground(1)), ReliableSendResult::OK);
        advance(ANNOUNCE_PERIOD);
        ASSERT_EQ(received.values, (std::vector<std::uint32_t>{1}));

        // The gateway, in the table too, finds no stream: dropped, counted, and it comes again.
        ASSERT_EQ(gatewaySender.send(ground(2)), ReliableSendResult::OK);
        advance(2 * RELIABLE_RETRY);
        EXPECT_EQ(received.values, (std::vector<std::uint32_t>{1}));
        EXPECT_GT(received.receiver.counters().receiversFull, 0U);

        // The drone is lost, then forgotten for a new node: its stream is free.
        m_drone.link().setDown(true);
        advance(LOST_AFTER + TICK_PERIOD);
        smallGround.link().inject(STRANGER_ADDRESS, hello(STRANGER_START));
        smallGround.link().inject(STRANGER_ADDRESS, announcementOf(STRANGER_ID));
        settle();
        EXPECT_FALSE(smallGround.manager.typeOf(DRONE_ID).has_value());
        advance(RELIABLE_RETRY + TICK_PERIOD);
        smallGround.manager.stop();

        EXPECT_EQ(received.values, (std::vector<std::uint32_t>{1, 2}));
        EXPECT_EQ(received.sources, (std::vector<NodeId>{DRONE_ID, GATEWAY_ID}));
        EXPECT_EQ(received.calls, 2U);
    }

} // namespace
} // namespace quadrille::datalink
