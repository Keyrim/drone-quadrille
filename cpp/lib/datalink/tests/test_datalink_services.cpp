#include "datalink_fixture.hpp"
#include "recording_service.hpp"
#include "stack_probe.hpp"
#include "test_messages.hpp" // IWYU pragma: keep

#include "datalink.pb.h"
#include "datalink/constants/datalink_constants.hpp"
#include "datalink/models/datalink_counters.hpp"
#include "datalink/models/destination.hpp"
#include "datalink/models/envelope.hpp"
#include "datalink/models/service_claim.hpp"
#include "datalink/services/abs_datalink_service_port.hpp"
#include "datalink/services/datalink_manager.hpp"
#include "datalink/services/message_watch.hpp"
#include "datalink/services/node_layer.hpp"
#include "datalink/types/datalink_wake_up.hpp"
#include "datalink/types/delivery.hpp"
#include "datalink/types/link_kind.hpp"
#include "datalink/types/neighbour.hpp"
#include "datalink/types/node_id.hpp"
#include "datalink/types/node_type.hpp"
#include "datalink/utilities/envelope_codec.hpp"
#include "test_messages.pb.h"

#include <act_ao/manual_active_object.hpp>
#include <act_os/clock.hpp>

#include <gtest/gtest.h>
#include <pb.h>
#include <pb_encode.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <format>
#include <functional>
#include <future>
#include <initializer_list>
#include <limits>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace quadrille::datalink
{
namespace
{

    using SysTime = act::os::Clock::time_point;
    using LinkServiceResult = DatalinkManager::LinkServiceResult;
    using std::chrono_literals::operator""ms;

    constexpr std::uint32_t VALUE = 7;
    constexpr std::uint32_t OTHER_ID = 5;
    constexpr std::array<std::uint8_t, 3> PAYLOAD{0x01, 0x02, 0x03};
    constexpr Neighbour STRANGER_ADDRESS = 7;
    /** @brief The start number of a node a test makes by hand: held by no node of the fixture */
    constexpr std::uint32_t STRANGER_START = 0xE00;
    constexpr Neighbour SMALL_NODE_ADDRESS = 9;
    constexpr NodeId SMALL_NODE_ID = 0xB3;
    constexpr NodeId FIRST_STRANGER_ID = 0xE1;
    constexpr NodeId SECOND_STRANGER_ID = 0xE2;
    constexpr std::size_t START_BYTES = 4;
    constexpr unsigned BYTE_BITS = 8;
    /** @brief How long another thread waits on the lock, to tell it is held */
    constexpr auto LOCK_WAIT = 10ms;

    /** @brief A message of the tests sent with an acknowledgement */
    datalink_test_TestAcked acked(std::uint32_t value)
    {
        datalink_test_TestAcked message = datalink_test_TestAcked_init_zero;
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

    /** @brief A visitor of the nodes of the port: writes each down, "b1 heard", "b1 lost" */
    void writeNodeDown(void *context, NodeId node, bool lost)
    {
        static_cast<std::vector<std::string> *>(context)->push_back(
            std::format("{:x} {}", node, lost ? "lost" : "heard"));
    }

    /** @brief A call of the port that runs a std::function given as its context */
    void runFunction(void *context)
    {
        (*static_cast<std::function<void()> *>(context))();
    }

    /** @brief Writes down the values of the TestAcked a watch gets */
    class AckedRecorder
    {
      public:
        explicit AckedRecorder(DatalinkManager &manager)
            : m_watch(
                  manager.watchMessages<datalink_test_TestAcked, &AckedRecorder::onMessage>(*this))
        {
        }

        // Written by the watch, even on a const recorder.
        mutable std::vector<std::uint32_t> values; ///< The values of the messages, in order

      private:
        void onMessage(NodeId /*source*/, const datalink_test_TestAcked &message)
        {
            values.push_back(message.value);
        }

        MessageWatch m_watch;
    };

    /** @brief Wake a node and run its turn, a number of times; returns the turns run */
    std::size_t runTurns(DatalinkManager &manager,
                         act::ao::ManualActiveObject<DatalinkWakeUp> &thread,
                         std::size_t turns)
    {
        std::size_t run = 0;
        for (std::size_t i = 0; i < turns; ++i)
        {
            DatalinkFixture::WakeUp(manager);
            run += thread.runOne() ? 1 : 0;
        }
        return run;
    }

    /**
     * @brief Take the lock of a manager from another thread
     * @param manager The manager
     * @return What its counters() returns, once the lock is free
     */
    std::future<DatalinkCounters> takeTheLockElsewhere(const DatalinkManager &manager)
    {
        return std::async(std::launch::async, [&manager] { return manager.counters(); });
    }

    /**
     * @brief Tell whether another thread waits on the lock
     * @param taken What takeTheLockElsewhere() returned
     * @return True when it is not ready after LOCK_WAIT
     */
    bool isWaitingOnTheLock(const std::future<DatalinkCounters> &taken)
    {
        return taken.wait_for(LOCK_WAIT) == std::future_status::timeout;
    }

    /** @brief The drone's service sends PAYLOAD as id MESSAGE_ID to the ground at its next turn */
    void sendToGroundAtNextTurn(RecordingService &service,
                                std::optional<NodeLayer::SendResult> &sent)
    {
        service.nextProcess = [&sent](AbsDatalinkServicePort &port, SysTime now) {
            sent = port.sendFromService(Destination::ToNode(DatalinkFixture::GROUND_ID),
                                        RecordingService::MESSAGE_ID,
                                        Delivery::ACKED,
                                        PAYLOAD,
                                        now);
        };
    }

    TEST_F(DatalinkFixture, AServiceGetsTheMessagesOfItsReservedId)
    {
        RecordingService droneService{m_drone.manager};
        const RecordingService groundService{m_ground.manager};
        advance(ANNOUNCE_PERIOD);

        std::optional<NodeLayer::SendResult> sent;
        sendToGroundAtNextTurn(droneService, sent);
        WakeUp(m_drone.manager);
        settle();

        EXPECT_EQ(sent, NodeLayer::SendResult::OK);
        EXPECT_EQ(groundService.messages, (std::vector<std::string>{"d1 4"}));
        EXPECT_EQ(groundService.payloads,
                  (std::vector<std::vector<std::uint8_t>>{{PAYLOAD.begin(), PAYLOAD.end()}}));
        EXPECT_EQ(m_ground.manager.counters().notTaken, 0U);
    }

    TEST_F(DatalinkFixture, AMessageNoServiceTakesIsCounted)
    {
        RecordingService droneService{m_drone.manager};
        advance(ANNOUNCE_PERIOD);

        std::optional<NodeLayer::SendResult> sent;
        sendToGroundAtNextTurn(droneService, sent);
        WakeUp(m_drone.manager);
        settle();

        EXPECT_EQ(sent, NodeLayer::SendResult::OK);
        EXPECT_EQ(m_ground.manager.counters().notTaken, 1U);
    }

    TEST_F(DatalinkFixture, AMessageIsOfferedInTheOrderOfLinkingUntilAServiceTakesIt)
    {
        RecordingService droneService{m_drone.manager};
        const RecordingService other{m_ground.manager,
                                     {.kind = ServiceKind::RELIABLE_SENDER, .messageId = OTHER_ID}};
        const RecordingService taker{m_ground.manager};
        const RecordingService after{
            m_ground.manager,
            {.kind = ServiceKind::RELIABLE_RECEIVER, .messageId = RecordingService::MESSAGE_ID}};
        advance(ANNOUNCE_PERIOD);

        std::optional<NodeLayer::SendResult> sent;
        sendToGroundAtNextTurn(droneService, sent);
        WakeUp(m_drone.manager);
        settle();

        // A claim of another kind is not the same claim.
        EXPECT_EQ(after.linked, LinkServiceResult::OK);
        EXPECT_EQ(other.messages, (std::vector<std::string>{"d1 4"}));
        EXPECT_EQ(taker.messages, (std::vector<std::string>{"d1 4"}));
        EXPECT_TRUE(after.messages.empty());
        EXPECT_EQ(m_ground.manager.counters().notTaken, 0U);
    }

    TEST_F(DatalinkFixture, AServiceIsToldTheNodesThatAppearAreLostAndForgotten)
    {
        const RecordingService droneService{m_drone.manager};
        advance(ANNOUNCE_PERIOD);
        EXPECT_EQ(droneService.nodes, (std::vector<std::string>{"appeared b1 backend"}));

        m_drone.link().setDown(true);
        advance(TIMING.neighbourLostAfter + LOST_AFTER + TICK_PERIOD);
        EXPECT_EQ(droneService.nodes,
                  (std::vector<std::string>{"appeared b1 backend", "lost b1 backend"}));

        // A table of one place: the node lost is forgotten for the next one.
        TestNode<1, 1> smallNode{
            m_clocks,
            m_time,
            {.id = SMALL_NODE_ID, .type = NodeType::BACKEND, .start = EXTRA_START},
            {{{.address = SMALL_NODE_ADDRESS}}}};
        const RecordingService smallService{smallNode.manager};
        ASSERT_TRUE(smallNode.start());
        settleAlso(smallNode.thread);
        smallNode.link().inject(STRANGER_ADDRESS, hello(STRANGER_START));
        smallNode.link().inject(STRANGER_ADDRESS, announcementOf(FIRST_STRANGER_ID));
        advance(LOST_AFTER + TICK_PERIOD);
        smallNode.link().inject(STRANGER_ADDRESS + 1, hello(STRANGER_START + 1));
        smallNode.link().inject(STRANGER_ADDRESS + 1, announcementOf(SECOND_STRANGER_ID));
        settle();
        smallNode.manager.stop();

        EXPECT_EQ(smallService.nodes,
                  (std::vector<std::string>{"appeared e1 flight-controller",
                                            "lost e1 flight-controller",
                                            "forgotten e1",
                                            "appeared e2 flight-controller"}));
    }

    TEST_F(DatalinkFixture, ASecondServiceOfTheSameClaimIsRefused)
    {
        RecordingService droneService{m_drone.manager};
        const RecordingService first{m_ground.manager};
        const RecordingService second{m_ground.manager};
        advance(ANNOUNCE_PERIOD);

        std::optional<NodeLayer::SendResult> sent;
        sendToGroundAtNextTurn(droneService, sent);
        WakeUp(m_drone.manager);
        settle();

        EXPECT_EQ(first.linked, LinkServiceResult::OK);
        EXPECT_EQ(second.linked, LinkServiceResult::CLAIMED);
        EXPECT_EQ(first.messages, (std::vector<std::string>{"d1 4"}));
        EXPECT_TRUE(second.messages.empty());
        EXPECT_TRUE(second.nodes.empty());
        EXPECT_EQ(second.processes, 0U);
        EXPECT_EQ(
            countLines(m_ground.sink.lines,
                       " ERROR datalink: service of kind 0 and message 4 already linked: the new "
                       "service is never called"),
            1U);
    }

    TEST_F(DatalinkFixture, AServiceCallsTheManagerWithTheLockReleased)
    {
        RecordingService droneService{m_drone.manager};
        const AckedRecorder received{m_ground.manager};
        advance(ANNOUNCE_PERIOD);

        std::optional<DatalinkManager::SendResult> sent;
        // Each future outlives the turn: it waits for the lock, which the turn holds.
        std::future<DatalinkCounters> takenBefore;
        std::future<DatalinkCounters> takenAfter;
        bool lockedBefore = false;
        bool lockedAfter = false;
        std::function<void()> callOut = [this, &sent] {
            // Takes the lock: the mutex asserts if this thread holds it.
            static_cast<void>(m_drone.manager.counters());
            sent = m_drone.manager.send(Destination::ToNode(GROUND_ID), acked(VALUE));
        };
        droneService.nextProcess = [&](AbsDatalinkServicePort &port, SysTime /*now*/) {
            takenBefore = takeTheLockElsewhere(m_drone.manager);
            lockedBefore = isWaitingOnTheLock(takenBefore);
            port.callUnlocked(&callOut, &runFunction);
            takenAfter = takeTheLockElsewhere(m_drone.manager);
            lockedAfter = isWaitingOnTheLock(takenAfter);
        };
        WakeUp(m_drone.manager);
        settle();

        EXPECT_TRUE(lockedBefore);
        EXPECT_TRUE(lockedAfter);
        EXPECT_EQ(sent, DatalinkManager::SendResult::OK);
        EXPECT_EQ(received.values, (std::vector<std::uint32_t>{VALUE}));
    }

    TEST_F(DatalinkFixture, RunLockedWakesTheThread)
    {
        const RecordingService droneService{m_drone.manager};
        settle();
        ASSERT_EQ(m_drone.thread.pending(), 0U);
        const std::size_t processesBefore = droneService.processes;

        std::future<DatalinkCounters> taken;
        bool locked = false;
        std::function<void()> call = [this, &taken, &locked] {
            taken = takeTheLockElsewhere(m_drone.manager);
            locked = isWaitingOnTheLock(taken);
        };
        AbsDatalinkServicePort &port = m_drone.manager;
        port.runLocked(&call, &runFunction);

        EXPECT_TRUE(locked);
        // Released: the other thread takes it, and so does this one, which the mutex asserts if
        // it still holds it.
        taken.wait();
        static_cast<void>(m_drone.manager.counters());
        EXPECT_EQ(m_drone.thread.pending(), 1U);
        EXPECT_TRUE(m_drone.thread.runOne());
        EXPECT_EQ(droneService.processes, processesBefore + 1);
    }

    TEST_F(DatalinkFixture, WakeUpsBeforeATurnMakeOneTurn)
    {
        settle();
        ASSERT_EQ(m_drone.thread.pending(), 0U);

        WakeUp(m_drone.manager);
        WakeUp(m_drone.manager);

        EXPECT_EQ(m_drone.thread.pending(), 1U);
        EXPECT_EQ(m_drone.thread.refusedCount(), 0U);
    }

    TEST_F(DatalinkFixture, AWakeUpDuringATurnMakesOneMoreTurn)
    {
        RecordingService droneService{m_drone.manager};
        settle();
        const std::size_t processesBefore = droneService.processes;

        // Twice in the turn, the lock released as a service calls out: one more turn only.
        AbsDatalinkServicePort &port = m_drone.manager;
        std::function<void()> wakeUpTwice = [&port] {
            WakeUp(port);
            WakeUp(port);
        };
        droneService.nextProcess = [&wakeUpTwice](AbsDatalinkServicePort &turnPort,
                                                  SysTime /*now*/) {
            turnPort.callUnlocked(&wakeUpTwice, &runFunction);
        };
        WakeUp(m_drone.manager);
        ASSERT_TRUE(m_drone.thread.runOne());
        EXPECT_EQ(m_drone.thread.pending(), 1U);

        EXPECT_TRUE(m_drone.thread.runOne());
        EXPECT_EQ(droneService.processes, processesBefore + 2);
        EXPECT_EQ(m_drone.thread.pending(), 0U);
        EXPECT_EQ(m_drone.thread.refusedCount(), 0U);
    }

    TEST_F(DatalinkFixture, ARefusedWakeUpDoesNotStallTheThread)
    {
        // A thread that holds the turn that runs only: a wake-up in the turn is refused.
        DroneNode lone{m_clocks,
                       m_time,
                       {.id = SMALL_NODE_ID, .type = NodeType::FLIGHT_CONTROLLER, .start = 1},
                       {{{.address = SMALL_NODE_ADDRESS}}},
                       1};
        RecordingService service{lone.manager};
        ASSERT_TRUE(lone.start());
        ASSERT_TRUE(lone.thread.runOne());
        AbsDatalinkServicePort &port = lone.manager;
        std::function<void()> wakeUp = [&port] { WakeUp(port); };
        service.nextProcess = [&wakeUp](AbsDatalinkServicePort &turnPort, SysTime /*now*/) {
            turnPort.callUnlocked(&wakeUp, &runFunction);
        };
        WakeUp(lone.manager);
        ASSERT_TRUE(lone.thread.runOne());
        ASSERT_EQ(lone.thread.refusedCount(), 1U);
        ASSERT_EQ(lone.thread.pending(), 0U);

        // The next wake-up is posted.
        WakeUp(lone.manager);
        EXPECT_EQ(lone.thread.pending(), 1U);
        lone.manager.stop();
    }

    TEST_F(DatalinkFixture, TheTickWakesUpEachPeriod)
    {
        settle();
        ASSERT_EQ(m_drone.thread.pending(), 0U);

        m_system.advance(TICK_PERIOD - std::chrono::microseconds{1});
        EXPECT_EQ(m_drone.thread.pending(), 0U);
        m_system.advance(std::chrono::microseconds{1});
        EXPECT_EQ(m_drone.thread.pending(), 1U);

        settle();
        m_system.advance(TICK_PERIOD);
        EXPECT_EQ(m_drone.thread.pending(), 1U);
    }

    TEST_F(DatalinkFixture, AServiceProcessesOncePerTurn)
    {
        RecordingService droneService{m_drone.manager};
        const AckedRecorder received{m_ground.manager};
        advance(ANNOUNCE_PERIOD);
        settle();
        const std::size_t processesBefore = droneService.processes;
        const std::size_t dataBefore = m_drone.link().countSent(LinkKind::DATA);

        // The message sent is given to the node layer, and so to the link, before process().
        std::size_t dataAtProcess = 0;
        droneService.nextProcess = [this, &dataAtProcess](AbsDatalinkServicePort & /*port*/,
                                                          SysTime /*now*/) {
            dataAtProcess = m_drone.link().countSent(LinkKind::DATA);
        };
        EXPECT_EQ(m_drone.manager.send(Destination::ToNode(GROUND_ID), acked(VALUE)),
                  DatalinkManager::SendResult::OK);
        EXPECT_TRUE(m_drone.thread.runOne());
        EXPECT_EQ(dataAtProcess, dataBefore + 1);
        EXPECT_EQ(droneService.processes, processesBefore + 1);

        EXPECT_EQ(runTurns(m_drone.manager, m_drone.thread, 2), 2U);
        EXPECT_EQ(droneService.processes, processesBefore + 3);
    }

    /** @brief What a service asks the port of the ground, the lock held */
    struct GroundSeen
    {
        bool known{false};                 ///< isKnownLockHeld()
        bool heard{false};                 ///< isHeard()
        bool room{false};                  ///< hasRoomTowards()
        std::vector<std::string> backends; ///< forEachNodeOfLockHeld() of BACKEND
    };

    /** @brief The service asks the port of the ground at its next turn */
    void askAtNextTurn(RecordingService &service, GroundSeen &seen)
    {
        seen = GroundSeen{};
        service.nextProcess = [&seen](AbsDatalinkServicePort &port, SysTime /*now*/) {
            seen.known = port.isKnownLockHeld(DatalinkFixture::GROUND_ID);
            seen.heard = port.isHeard(DatalinkFixture::GROUND_ID);
            seen.room = port.hasRoomTowards(DatalinkFixture::GROUND_ID);
            port.forEachNodeOfLockHeld(NodeType::BACKEND, &seen.backends, &writeNodeDown);
        };
    }

    TEST_F(DatalinkFixture, ThePortTellsTheNodesToAnyThreadTakingTheLock)
    {
        AbsDatalinkServicePort &port = m_drone.manager;
        EXPECT_FALSE(port.isKnown(GROUND_ID));
        advance(ANNOUNCE_PERIOD);

        std::vector<std::string> backends;
        std::vector<std::string> gateways;
        EXPECT_TRUE(port.isKnown(GROUND_ID));
        EXPECT_FALSE(port.isKnown(SMALL_NODE_ID));
        port.forEachNodeOf(NodeType::BACKEND, &backends, &writeNodeDown);
        port.forEachNodeOf(NodeType::GATEWAY, &gateways, &writeNodeDown);
        EXPECT_EQ(backends, (std::vector<std::string>{"b1 heard"}));
        EXPECT_TRUE(gateways.empty());

        // In the call of runLocked(), the lock held.
        bool knownUnderLock = false;
        std::function<void()> call = [&port, &knownUnderLock] {
            knownUnderLock = port.isKnownLockHeld(GROUND_ID);
        };
        port.runLocked(&call, &runFunction);
        EXPECT_TRUE(knownUnderLock);

        // Lost, but still in the table.
        m_drone.link().setDown(true);
        advance(TIMING.neighbourLostAfter + LOST_AFTER + TICK_PERIOD);
        backends.clear();
        port.forEachNodeOf(NodeType::BACKEND, &backends, &writeNodeDown);
        EXPECT_TRUE(port.isKnown(GROUND_ID));
        EXPECT_EQ(backends, (std::vector<std::string>{"b1 lost"}));
    }

    TEST_F(DatalinkFixture, ThePortTellsTheNodesToAServiceHoldingTheLock)
    {
        RecordingService droneService{m_drone.manager};
        advance(ANNOUNCE_PERIOD);

        GroundSeen seen;
        askAtNextTurn(droneService, seen);
        WakeUp(m_drone.manager);
        settle();
        EXPECT_TRUE(seen.known);
        EXPECT_TRUE(seen.heard);
        EXPECT_TRUE(seen.room);
        EXPECT_EQ(seen.backends, (std::vector<std::string>{"b1 heard"}));

        // Lost, but still in the table.
        m_drone.link().setDown(true);
        advance(TIMING.neighbourLostAfter + LOST_AFTER + TICK_PERIOD);
        askAtNextTurn(droneService, seen);
        WakeUp(m_drone.manager);
        settle();
        EXPECT_TRUE(seen.known);
        EXPECT_FALSE(seen.heard);
        EXPECT_FALSE(seen.room);
        EXPECT_EQ(seen.backends, (std::vector<std::string>{"b1 lost"}));
    }

    TEST_F(DatalinkFixture, AServiceCountsAPayloadThatDoesNotDecode)
    {
        RecordingService droneService{m_drone.manager};
        settle();
        const std::uint32_t before = m_drone.manager.counters().node.malformed;

        droneService.nextProcess = [](AbsDatalinkServicePort &port, SysTime /*now*/) {
            port.countMalformed();
        };
        WakeUp(m_drone.manager);
        settle();

        EXPECT_EQ(m_drone.manager.counters().node.malformed, before + 1);
    }

    TEST_F(DatalinkFixture, AServiceUnlinkedIsCalledNoMore)
    {
        RecordingService droneService{m_drone.manager};
        RecordingService groundService{m_ground.manager};
        advance(ANNOUNCE_PERIOD);
        const std::size_t processes = groundService.processes;
        EXPECT_GT(processes, 0U);

        m_ground.manager.unlinkService(groundService.link());
        std::optional<NodeLayer::SendResult> sent;
        sendToGroundAtNextTurn(droneService, sent);
        WakeUp(m_drone.manager);
        advance(ANNOUNCE_PERIOD);

        EXPECT_EQ(sent, NodeLayer::SendResult::OK);
        EXPECT_EQ(groundService.processes, processes);
        EXPECT_TRUE(groundService.messages.empty());
        EXPECT_EQ(m_ground.manager.counters().notTaken, 1U);
    }

    /** @return The stack the probe of the test reads, set by the test */
    std::uint32_t &stackLeft()
    {
        static std::uint32_t LEFT = 0;
        return LEFT;
    }

    /** @brief What the probe of the test reads in the thread of the drone */
    std::uint32_t readStackLeft()
    {
        return stackLeft();
    }

    TEST_F(DatalinkFixture, AStackProbeKeepsTheLeastStackLeftOfTheTurns)
    {
        const StackProbe probe{m_drone.manager, &readStackLeft};
        // No turn yet.
        EXPECT_EQ(probe.leastFree(), std::numeric_limits<std::uint32_t>::max());

        for (const std::uint32_t left : {300U, 200U, 250U})
        {
            stackLeft() = left;
            WakeUp(m_drone.manager);
            settle();
        }

        EXPECT_EQ(probe.leastFree(), 200U);
    }

} // namespace
} // namespace quadrille::datalink
