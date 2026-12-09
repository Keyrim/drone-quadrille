#include "datalink_fixture.hpp"
#include "memory_link.hpp"
#include "multi_drone_fixture.hpp"

#include "datalink/constants/datalink_constants.hpp"
#include "datalink/models/each_send_outcome.hpp"
#include "datalink/models/reliable_counters.hpp"
#include "datalink/models/reliable_receive_state.hpp"
#include "datalink/models/reliable_receiver_buffers.hpp"
#include "datalink/models/reliable_sender_buffers.hpp"
#include "datalink/services/datalink_manager.hpp"
#include "datalink/services/each_of_type_sender.hpp"
#include "datalink/services/one_of_type_sender.hpp"
#include "datalink/services/reliable_receiver.hpp"
#include "datalink/services/reliable_sender_base.hpp"
#include "datalink/types/neighbour.hpp"
#include "datalink/types/node_id.hpp"
#include "datalink/types/node_type.hpp"
#include "datalink/types/take_result.hpp"
#include "diag/services/abs_log_sink.hpp"
#include "diag/services/diag_manager.hpp"
#include "test_messages.pb.h"
#include "time/types/clocks.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <iterator>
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

    constexpr NodeId NEW_GROUND_ID = 0xB2;
    constexpr NodeId SMALL_DRONE_ID = 0xD4;
    constexpr Neighbour OTHER_GROUND_ADDRESS = 8;
    constexpr std::uint32_t SECOND_START = 2;
    constexpr std::size_t SLOTS = 4;
    constexpr std::size_t HELD = 3;
    constexpr std::size_t VALUES = 10;
    constexpr std::size_t LOG_SLOTS = 16;
    /** @brief Long enough for a record sent to a node heard to be acknowledged */
    constexpr time::Duration ACKED_WITHIN = 4 * RELIABLE_ACK_PERIOD;
    constexpr time::Duration CUT_FOR = 2s;

    /** @brief A message of the tests sent through the reliable delivery */
    datalink_test_TestGround ground(std::uint32_t value)
    {
        datalink_test_TestGround message = datalink_test_TestGround_init_zero;
        message.value = value;
        return message;
    }

    /** @brief A line of the tests sent through the reliable delivery */
    datalink_test_TestLog logLine(std::string_view text)
    {
        datalink_test_TestLog message = datalink_test_TestLog_init_zero;
        const std::size_t size = std::min(text.size(), std::size(message.text) - 1);
        std::copy_n(text.begin(), size, std::begin(message.text));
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

    /** @brief Writes down the TestGround its receiver takes */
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

    /** @brief Writes down the texts of the TestLog its receiver takes */
    class LogReceived
    {
      public:
        LogReceived(DatalinkManager &manager, std::span<ReliableReceiveState> streams)
            : receiver(manager.receiveReliable<datalink_test_TestLog, &LogReceived::onRecord>(
                  *this, streams))
        {
        }

        /**
         * @brief Count the texts taken that hold a text
         * @param text The text looked for
         * @return The count
         */
        [[nodiscard]] std::size_t count(std::string_view text) const
        {
            return static_cast<std::size_t>(
                std::ranges::count_if(texts, [text](const std::string &each) {
                    return each.find(text) != std::string::npos;
                }));
        }

        // Written by the receiver, even on a const recorder.
        mutable std::vector<std::string> texts; ///< The texts of the records taken, in order

      private:
        TakeResult onRecord(NodeId /*source*/, const datalink_test_TestLog &message)
        {
            texts.emplace_back(static_cast<const char *>(message.text));
            return TakeResult::OK;
        }

      public:
        ReliableReceiver receiver; ///< The receiver of the TestLog
    };

    /** @brief A sink of the logs of a node that sends each line through a sender of its own
     *         datalink */
    class SenderLogSink : public diag::AbsLogSink
    {
      public:
        explicit SenderLogSink(OneOfTypeSender<datalink_test_TestLog> &sender)
            : m_sender(sender)
        {
        }

        [[nodiscard]] StartResult start() override
        {
            return StartResult::OK;
        }

        void write(std::string_view line) override
        {
            results.push_back(m_sender.send(logLine(line)));
        }

        std::vector<ReliableSendResult> results; ///< What each send answered, in order

      private:
        OneOfTypeSender<datalink_test_TestLog> &m_sender;
    };

    /**
     * @brief Send the values first to last
     * @return True when the sender kept each
     */
    bool sendValues(OneOfTypeSender<datalink_test_TestGround> &sender,
                    std::uint32_t first,
                    std::uint32_t last)
    {
        bool kept = true;
        for (std::uint32_t value = first; value <= last; ++value)
        {
            kept = sender.send(ground(value)) == ReliableSendResult::OK && kept;
        }
        return kept;
    }

    /** @brief The texts "line first" to "line last", in order */
    std::vector<std::string> lines(std::uint32_t first, std::uint32_t last)
    {
        std::vector<std::string> texts;
        for (std::uint32_t value = first; value <= last; ++value)
        {
            texts.push_back("line " + std::to_string(value));
        }
        return texts;
    }

    /**
     * @brief Send the lines "line first" to "line last"
     * @return True when the sender kept each
     */
    bool sendLines(OneOfTypeSender<datalink_test_TestLog> &sender,
                   std::uint32_t first,
                   std::uint32_t last)
    {
        bool kept = true;
        for (const std::string &text : lines(first, last))
        {
            kept = sender.send(logLine(text)) == ReliableSendResult::OK && kept;
        }
        return kept;
    }

    /** @brief What sendEach() was answered */
    struct EachSends
    {
        std::size_t notOk{0};               ///< The sends whose result was not OK
        std::vector<std::uint32_t> taken;   ///< The streams that took each send, in order
        std::vector<std::uint32_t> refused; ///< The streams that refused each send, in order
    };

    /**
     * @brief Send the values first to last to each drone, moving the time after each
     * @param sender The sender
     * @param first The first value
     * @param last The last value
     * @param after Called after each send
     * @return What each send answered
     */
    template <class TAfter>
    EachSends sendEach(EachOfTypeSender<datalink_test_TestGround> &sender,
                       std::uint32_t first,
                       std::uint32_t last,
                       TAfter after)
    {
        EachSends sends;
        for (std::uint32_t value = first; value <= last; ++value)
        {
            const EachSendOutcome outcome = sender.send(ground(value));
            sends.notOk += outcome.result == ReliableSendResult::OK ? 0 : 1;
            sends.taken.push_back(outcome.taken);
            sends.refused.push_back(outcome.refused);
            after();
        }
        return sends;
    }

    /** @brief Send the values first to last to each drone at once */
    EachSends sendEach(EachOfTypeSender<datalink_test_TestGround> &sender,
                       std::uint32_t first,
                       std::uint32_t last)
    {
        return sendEach(sender, first, last, [] {});
    }

    /** @brief The same count of streams for each of a number of sends */
    std::vector<std::uint32_t> repeated(std::size_t sends, std::size_t streams)
    {
        return std::vector<std::uint32_t>(sends, static_cast<std::uint32_t>(streams));
    }

    TEST_F(DatalinkFixture, OneSendsToTheBackendHeard)
    {
        ReliableReceiverBuffers<NODES> receiverBuffers;
        const GroundReceived received{m_ground.manager, receiverBuffers.streams()};
        advance(ANNOUNCE_PERIOD);
        // Made once the ground is heard: it finds it in the table.
        ReliableSenderBuffers<1, SLOTS> senderBuffers;
        OneOfTypeSender<datalink_test_TestGround> sender{m_drone.manager,
                                                         NodeType::BACKEND,
                                                         senderBuffers.storage()};

        ASSERT_TRUE(sendValues(sender, 1, SLOTS));
        advance(RELIABLE_RETRY);

        EXPECT_EQ(received.values, range(1, SLOTS));
        EXPECT_EQ(received.sources, std::vector<NodeId>(SLOTS, DRONE_ID));
        // Each was acknowledged: every place is free again.
        EXPECT_TRUE(sendValues(sender, SLOTS + 1, 2 * SLOTS));
        EXPECT_EQ(m_drone.manager.counters().notTaken, 0U);
        EXPECT_EQ(sender.counters().refusedFull, 0U);
    }

    TEST_F(DatalinkFixture, OneOfTypeSenderHeldDropsToZeroOnceAcknowledged)
    {
        ReliableReceiverBuffers<NODES> receiverBuffers;
        const GroundReceived received{m_ground.manager, receiverBuffers.streams()};
        advance(ANNOUNCE_PERIOD);
        ReliableSenderBuffers<1, VALUES> senderBuffers;
        OneOfTypeSender<datalink_test_TestGround> sender{m_drone.manager,
                                                         NodeType::BACKEND,
                                                         senderBuffers.storage()};

        ASSERT_TRUE(sendValues(sender, 1, VALUES));
        EXPECT_EQ(sender.held(), VALUES);

        advance(ACKED_WITHIN);

        EXPECT_EQ(received.values, range(1, VALUES));
        EXPECT_EQ(sender.held(), 0U);
    }

    TEST_F(DatalinkFixture, OneKeepsItsRecordsWhileNoBackendIsHeard)
    {
        ReliableReceiverBuffers<NODES> receiverBuffers;
        const GroundReceived received{m_ground.manager, receiverBuffers.streams()};
        ReliableSenderBuffers<1, SLOTS> senderBuffers;
        OneOfTypeSender<datalink_test_TestGround> sender{m_drone.manager,
                                                         NodeType::BACKEND,
                                                         senderBuffers.storage()};

        // No backend heard: kept.
        m_drone.link().setDown(true);
        ASSERT_TRUE(sendValues(sender, 1, HELD));
        advance(RELIABLE_RETRY);
        ASSERT_FALSE(m_drone.manager.typeOf(GROUND_ID).has_value());

        m_drone.link().setDown(false);
        advance(ANNOUNCE_PERIOD + RELIABLE_RETRY);

        EXPECT_EQ(received.values, range(1, HELD));
        EXPECT_EQ(received.calls, HELD);
    }

    TEST_F(DatalinkFixture, OneFollowsABackendRestartedWithANewIdentity)
    {
        ReliableReceiverBuffers<NODES> oldBuffers;
        const GroundReceived oldReceived{m_ground.manager, oldBuffers.streams()};
        ReliableSenderBuffers<1, SLOTS> senderBuffers;
        OneOfTypeSender<datalink_test_TestGround> sender{m_drone.manager,
                                                         NodeType::BACKEND,
                                                         senderBuffers.storage()};
        advance(ANNOUNCE_PERIOD);
        ASSERT_TRUE(sendValues(sender, 1, HELD));
        advance(RELIABLE_RETRY);
        ASSERT_EQ(oldReceived.values, range(1, HELD));

        // The ground stops; the records sent then are held for the next backend.
        m_ground.manager.stop();
        ASSERT_TRUE(sendValues(sender, HELD + 1, 2 * HELD));
        advance(ANNOUNCE_PERIOD);

        // It starts again as a new identity, heard before the old one is lost.
        GroundNode newGround{
            m_time,
            {.id = NEW_GROUND_ID, .type = NodeType::BACKEND, .start = SECOND_START},
            {{{.address = GROUND_ADDRESS, .fixedNeighbour = std::nullopt}}}};
        MemoryLink::Connect(m_drone.link(), newGround.link());
        ReliableReceiverBuffers<NODES> newBuffers;
        const GroundReceived newReceived{newGround.manager, newBuffers.streams()};
        ASSERT_TRUE(newGround.start());
        settleAlso(newGround.driver);
        advance(LOST_AFTER + ANNOUNCE_PERIOD + RELIABLE_RETRY);

        EXPECT_EQ(sorted(newReceived.values), range(HELD + 1, 2 * HELD));
        EXPECT_EQ(newReceived.calls, HELD);
        EXPECT_EQ(oldReceived.values, range(1, HELD));
        // Every record is acknowledged: the places are free.
        EXPECT_TRUE(sendValues(sender, 1, SLOTS));
        EXPECT_EQ(sender.counters().droppedForgotten, 0U);
        newGround.manager.stop();
    }

    TEST_F(DatalinkFixture, OneMovesToAnotherBackendHeardWhenItsTargetIsLost)
    {
        // A second backend on the link of the drone, one to several: the drone hears both.
        GroundNode otherGround{
            m_time,
            {.id = NEW_GROUND_ID, .type = NodeType::BACKEND, .start = FIRST_START},
            {{{.address = OTHER_GROUND_ADDRESS, .fixedNeighbour = DRONE_ADDRESS}}}};
        MemoryLink::Join(m_drone.link(), otherGround.link());
        ASSERT_TRUE(otherGround.start());
        settleAlso(otherGround.driver);
        ReliableReceiverBuffers<NODES> groundBuffers;
        const GroundReceived groundReceived{m_ground.manager, groundBuffers.streams()};
        ReliableReceiverBuffers<NODES> otherBuffers;
        const GroundReceived otherReceived{otherGround.manager, otherBuffers.streams()};
        ReliableSenderBuffers<1, SLOTS> senderBuffers;
        OneOfTypeSender<datalink_test_TestGround> sender{m_drone.manager,
                                                         NodeType::BACKEND,
                                                         senderBuffers.storage()};
        advance(ANNOUNCE_PERIOD);
        ASSERT_EQ(m_drone.manager.typeOf(GROUND_ID), NodeType::BACKEND);
        ASSERT_EQ(m_drone.manager.typeOf(NEW_GROUND_ID), NodeType::BACKEND);
        ASSERT_TRUE(sendValues(sender, 1, HELD));
        advance(RELIABLE_RETRY);

        // The target is one of them, whichever was heard first: it stops.
        const bool groundTargeted = groundReceived.values == range(1, HELD);
        GroundNode &target = groundTargeted ? m_ground : otherGround;
        const GroundReceived &other = groundTargeted ? otherReceived : groundReceived;
        ASSERT_TRUE(other.values.empty());
        target.manager.stop();
        ASSERT_TRUE(sendValues(sender, HELD + 1, 2 * HELD));
        advance(LOST_AFTER + ANNOUNCE_PERIOD + RELIABLE_RETRY);
        otherGround.manager.stop();

        EXPECT_EQ(sorted(other.values), range(HELD + 1, 2 * HELD));
        EXPECT_EQ(other.calls, HELD);
    }

    TEST_F(DatalinkFixture, OneTakesANewBackendWhenItsTargetIsAlreadyLost)
    {
        ReliableSenderBuffers<1, SLOTS> senderBuffers;
        OneOfTypeSender<datalink_test_TestGround> sender{m_drone.manager,
                                                         NodeType::BACKEND,
                                                         senderBuffers.storage()};
        advance(ANNOUNCE_PERIOD);

        // The ground stops, and is lost, still in the table, before a new backend appears.
        m_ground.manager.stop();
        advance(LOST_AFTER + ANNOUNCE_PERIOD);
        ASSERT_EQ(m_drone.manager.typeOf(GROUND_ID), NodeType::BACKEND);
        ASSERT_TRUE(sendValues(sender, 1, HELD));

        GroundNode newGround{
            m_time,
            {.id = NEW_GROUND_ID, .type = NodeType::BACKEND, .start = SECOND_START},
            {{{.address = GROUND_ADDRESS, .fixedNeighbour = std::nullopt}}}};
        MemoryLink::Connect(m_drone.link(), newGround.link());
        ReliableReceiverBuffers<NODES> newBuffers;
        const GroundReceived newReceived{newGround.manager, newBuffers.streams()};
        ASSERT_TRUE(newGround.start());
        settleAlso(newGround.driver);
        advance(ANNOUNCE_PERIOD + RELIABLE_RETRY);
        newGround.manager.stop();

        EXPECT_EQ(sorted(newReceived.values), range(1, HELD));
        EXPECT_EQ(newReceived.calls, HELD);
    }

    TEST_F(DatalinkFixture, OneKeepsItsRecordsWhenItsBackendIsForgottenFromAFullTable)
    {
        // A drone of a table of one place, joined to the ground.
        TestNode<1, 1> smallDrone{
            m_time,
            {.id = SMALL_DRONE_ID, .type = NodeType::FLIGHT_CONTROLLER, .start = FIRST_START},
            {{{.address = DRONE_ADDRESS, .fixedNeighbour = GROUND_ADDRESS}}}};
        ASSERT_TRUE(smallDrone.start());
        MemoryLink::Connect(smallDrone.link(), m_ground.link());
        settleAlso(smallDrone.driver);
        ReliableReceiverBuffers<NODES> oldBuffers;
        const GroundReceived oldReceived{m_ground.manager, oldBuffers.streams()};
        ReliableSenderBuffers<1, SLOTS> senderBuffers;
        OneOfTypeSender<datalink_test_TestGround> sender{smallDrone.manager,
                                                         NodeType::BACKEND,
                                                         senderBuffers.storage()};
        advance(ANNOUNCE_PERIOD);
        ASSERT_TRUE(sendValues(sender, 1, HELD));
        advance(RELIABLE_RETRY);
        ASSERT_EQ(oldReceived.values, range(1, HELD));

        // The ground stops; the drone loses it, and holds the records sent then.
        m_ground.manager.stop();
        advance(LOST_AFTER + ANNOUNCE_PERIOD);
        ASSERT_TRUE(sendValues(sender, HELD + 1, 2 * HELD));

        // A new backend takes the only place: the old one is forgotten before it appears.
        GroundNode newGround{
            m_time,
            {.id = NEW_GROUND_ID, .type = NodeType::BACKEND, .start = SECOND_START},
            {{{.address = GROUND_ADDRESS, .fixedNeighbour = std::nullopt}}}};
        MemoryLink::Connect(smallDrone.link(), newGround.link());
        ReliableReceiverBuffers<NODES> newBuffers;
        const GroundReceived newReceived{newGround.manager, newBuffers.streams()};
        ASSERT_TRUE(newGround.start());
        settleAlso(newGround.driver);
        advance(ANNOUNCE_PERIOD + RELIABLE_RETRY);
        ASSERT_FALSE(smallDrone.manager.typeOf(GROUND_ID).has_value());
        ASSERT_EQ(smallDrone.manager.typeOf(NEW_GROUND_ID), NodeType::BACKEND);

        EXPECT_EQ(sorted(newReceived.values), range(HELD + 1, 2 * HELD));
        EXPECT_EQ(newReceived.calls, HELD);
        EXPECT_EQ(sender.counters().droppedForgotten, 0U);
        newGround.manager.stop();
        smallDrone.manager.stop();
    }

    TEST_F(DatalinkFixture, TwoSendersOfOneNodeToOneDestinationEachTakeTheirOwnAcks)
    {
        ReliableReceiverBuffers<NODES> groundBuffers;
        const GroundReceived groundReceived{m_ground.manager, groundBuffers.streams()};
        ReliableReceiverBuffers<NODES> logBuffers;
        const LogReceived logReceived{m_ground.manager, logBuffers.streams()};
        ReliableSenderBuffers<1, SLOTS> groundSenderBuffers;
        OneOfTypeSender<datalink_test_TestGround> groundSender{m_drone.manager,
                                                               NodeType::BACKEND,
                                                               groundSenderBuffers.storage()};
        ReliableSenderBuffers<1, SLOTS> logSenderBuffers;
        OneOfTypeSender<datalink_test_TestLog> logSender{m_drone.manager,
                                                         NodeType::BACKEND,
                                                         logSenderBuffers.storage()};
        advance(ANNOUNCE_PERIOD);

        ASSERT_TRUE(sendValues(groundSender, 1, SLOTS));
        ASSERT_TRUE(sendLines(logSender, 1, SLOTS));
        advance(RELIABLE_RETRY);

        EXPECT_EQ(groundReceived.values, range(1, SLOTS));
        EXPECT_EQ(logReceived.texts, lines(1, SLOTS));
        // Each sender took the acknowledgements of its own records: its places are free again.
        EXPECT_TRUE(sendValues(groundSender, SLOTS + 1, 2 * SLOTS));
        EXPECT_TRUE(sendLines(logSender, SLOTS + 1, 2 * SLOTS));
        EXPECT_EQ(m_drone.manager.counters().notTaken, 0U);
        EXPECT_EQ(m_ground.manager.counters().notTaken, 0U);
    }

    TEST_F(DatalinkFixture, ALogOfDatalinkGoesBackIntoAOneSenderWithNoDeadlock)
    {
        ReliableReceiverBuffers<NODES> receiverBuffers;
        const LogReceived received{m_ground.manager, receiverBuffers.streams()};
        ReliableSenderBuffers<1, LOG_SLOTS> senderBuffers;
        OneOfTypeSender<datalink_test_TestLog> sender{m_drone.manager,
                                                      NodeType::BACKEND,
                                                      senderBuffers.storage()};
        // The logs of the drone, datalink included, go through the sender: a log written with the
        // lock of datalink held would take it again, which the manual driver fails.
        SenderLogSink sink{sender};
        ASSERT_EQ(m_drone.diag.addSink(sink), diag::DiagManager::AddSinkResult::OK);

        advance(ANNOUNCE_PERIOD + RELIABLE_RETRY);
        // Nothing more is logged by datalink into the sink, destroyed before the drone.
        m_drone.manager.stop();

        EXPECT_EQ(received.count("datalink: node appeared: backend 00000000000000b1"), 1U);
        EXPECT_FALSE(sink.results.empty());
        EXPECT_EQ(std::ranges::count(sink.results, ReliableSendResult::OK),
                  static_cast<std::ptrdiff_t>(sink.results.size()));
    }

    TEST_F(MultiDroneFixture, EachSendsACopyToEveryDrone)
    {
        std::array<ReliableReceiverBuffers<NODES>, DRONES> receiverBuffers;
        const GroundReceived first{drone(0).manager, receiverBuffers.at(0).streams()};
        const GroundReceived second{drone(1).manager, receiverBuffers.at(1).streams()};
        const GroundReceived third{drone(2).manager, receiverBuffers.at(2).streams()};
        advance(ANNOUNCE_PERIOD);
        // Made once the drones are heard: it finds them in the table.
        ReliableSenderBuffers<DRONES, SLOTS> senderBuffers;
        EachOfTypeSender<datalink_test_TestGround> sender{m_ground.manager,
                                                          NodeType::FLIGHT_CONTROLLER,
                                                          senderBuffers.storage()};

        const EachSends sends = sendEach(sender, 1, SLOTS);
        advance(RELIABLE_RETRY);

        EXPECT_EQ(sends.notOk, 0U);
        EXPECT_EQ(sends.taken, repeated(SLOTS, DRONES));
        EXPECT_EQ(sends.refused, repeated(SLOTS, 0));

        EXPECT_EQ(first.values, range(1, SLOTS));
        EXPECT_EQ(second.values, range(1, SLOTS));
        EXPECT_EQ(third.values, range(1, SLOTS));
        // Each copy was acknowledged: every place is free again.
        EXPECT_EQ(sender.send(ground(SLOTS + 1)).taken, DRONES);
        EXPECT_EQ(sender.counters().refusedNoStream, 0U);
        EXPECT_EQ(m_ground.manager.counters().notTaken, 0U);
    }

    TEST_F(MultiDroneFixture, EachGoesOnWhenOneDroneStopsAcknowledging)
    {
        std::array<ReliableReceiverBuffers<NODES>, DRONES> receiverBuffers;
        const GroundReceived first{drone(0).manager, receiverBuffers.at(0).streams()};
        const GroundReceived second{drone(1).manager, receiverBuffers.at(1).streams()};
        const GroundReceived third{drone(2).manager, receiverBuffers.at(2).streams()};
        ReliableSenderBuffers<DRONES, SLOTS> senderBuffers;
        EachOfTypeSender<datalink_test_TestGround> sender{m_ground.manager,
                                                          NodeType::FLIGHT_CONTROLLER,
                                                          senderBuffers.storage()};
        advance(ANNOUNCE_PERIOD);

        // The third drone sends nothing more: no acknowledgement comes back from it.
        drone(2).link().setDown(true);
        const EachSends sends = sendEach(sender, 1, VALUES, [this] { advance(ACKED_WITHIN); });
        advance(RELIABLE_RETRY);

        EXPECT_EQ(first.values, range(1, VALUES));
        EXPECT_EQ(second.values, range(1, VALUES));
        // The stream of the third holds its first SLOTS records, and refuses the rest alone.
        std::vector<std::uint32_t> taken = repeated(SLOTS, DRONES);
        std::vector<std::uint32_t> refused = repeated(SLOTS, 0);
        std::ranges::copy(repeated(VALUES - SLOTS, DRONES - 1), std::back_inserter(taken));
        std::ranges::copy(repeated(VALUES - SLOTS, 1), std::back_inserter(refused));
        EXPECT_EQ(sends.notOk, 0U);
        EXPECT_EQ(sends.taken, taken);
        EXPECT_EQ(sends.refused, refused);
        EXPECT_EQ(sender.counters().refusedFull, VALUES - SLOTS);
    }

    TEST_F(MultiDroneFixture, EachKeepsTheRecordsOfADroneLostButKnown)
    {
        std::array<ReliableReceiverBuffers<NODES>, DRONES> receiverBuffers;
        const GroundReceived first{drone(0).manager, receiverBuffers.at(0).streams()};
        const GroundReceived second{drone(1).manager, receiverBuffers.at(1).streams()};
        const GroundReceived third{drone(2).manager, receiverBuffers.at(2).streams()};
        ReliableSenderBuffers<DRONES, SLOTS> senderBuffers;
        EachOfTypeSender<datalink_test_TestGround> sender{m_ground.manager,
                                                          NodeType::FLIGHT_CONTROLLER,
                                                          senderBuffers.storage()};
        advance(ANNOUNCE_PERIOD);

        // The third drone is cut 2 s: the ground loses it, and keeps it in its table.
        cut(2, true);
        advance(LOST_AFTER + ANNOUNCE_PERIOD);
        ASSERT_EQ(m_ground.manager.typeOf(THIRD_DRONE_ID), NodeType::FLIGHT_CONTROLLER);
        const EachSends sends = sendEach(sender, 1, HELD);
        EXPECT_EQ(sends.taken, repeated(HELD, DRONES));
        advance(CUT_FOR - LOST_AFTER - ANNOUNCE_PERIOD);
        EXPECT_TRUE(third.values.empty());

        cut(2, false);
        advance(2 * ANNOUNCE_PERIOD + RELIABLE_RETRY);

        EXPECT_EQ(first.values, range(1, HELD));
        EXPECT_EQ(second.values, range(1, HELD));
        EXPECT_EQ(sorted(third.values), range(1, HELD));
        EXPECT_EQ(third.calls, HELD);
        EXPECT_EQ(sender.counters().droppedForgotten, 0U);
    }

    TEST_F(MultiDroneFixture, EachRefusesANewDroneWhenEveryStreamIsTaken)
    {
        std::array<ReliableReceiverBuffers<NODES>, DRONES> receiverBuffers;
        const GroundReceived first{drone(0).manager, receiverBuffers.at(0).streams()};
        const GroundReceived second{drone(1).manager, receiverBuffers.at(1).streams()};
        const GroundReceived third{drone(2).manager, receiverBuffers.at(2).streams()};
        ReliableSenderBuffers<2, SLOTS> senderBuffers;
        EachOfTypeSender<datalink_test_TestGround> sender{m_ground.manager,
                                                          NodeType::FLIGHT_CONTROLLER,
                                                          senderBuffers.storage()};
        advance(ANNOUNCE_PERIOD);

        EXPECT_EQ(sender.counters().refusedNoStream, 1U);
        const EachSends sends = sendEach(sender, 1, HELD);
        advance(RELIABLE_RETRY);

        EXPECT_EQ(sends.taken, repeated(HELD, 2));
        EXPECT_EQ(sends.refused, repeated(HELD, 0));

        // Two drones get every value, the one refused none.
        const std::array<const GroundReceived *, DRONES> drones{&first, &second, &third};
        const auto delivered = std::ranges::count_if(drones, [](const GroundReceived *each) {
            return each->values == range(1, HELD);
        });
        const auto empty = std::ranges::count_if(drones, [](const GroundReceived *each) {
            return each->values.empty();
        });
        EXPECT_EQ(delivered, 2);
        EXPECT_EQ(empty, 1);
    }

} // namespace
} // namespace quadrille::datalink
