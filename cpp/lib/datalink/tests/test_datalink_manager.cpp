#include "capture_log_sink.hpp"
#include "datalink_fixture.hpp"
#include "memory_link.hpp"
#include "test_messages.hpp" // IWYU pragma: keep

#include "datalink.pb.h"
#include "datalink/constants/datalink_constants.hpp"
#include "datalink/models/datalink_buffers.hpp"
#include "datalink/models/datalink_counters.hpp"
#include "datalink/models/destination.hpp"
#include "datalink/models/envelope.hpp"
#include "datalink/models/link_config.hpp"
#include "datalink/models/reliable_receiver_buffers.hpp"
#include "datalink/models/reliable_sender_buffers.hpp"
#include "datalink/models/transport_counters.hpp"
#include "datalink/services/abs_link.hpp"
#include "datalink/services/abs_link_listener.hpp"
#include "datalink/services/datalink_manager.hpp"
#include "datalink/services/message_watch.hpp"
#include "datalink/services/node_watch.hpp"
#include "datalink/services/one_of_type_sender.hpp"
#include "datalink/services/reliable_receiver.hpp"
#include "datalink/services/reliable_sender.hpp"
#include "datalink/services/reliable_sender_base.hpp"
#include "datalink/types/datalink_wake_up.hpp"
#include "datalink/types/link_kind.hpp"
#include "datalink/types/neighbour.hpp"
#include "datalink/types/node_id.hpp"
#include "datalink/types/node_type.hpp"
#include "datalink/types/take_result.hpp"
#include "datalink/utilities/envelope_codec.hpp"
#include "diag/services/abs_log_sink.hpp"
#include "diag/services/diag_manager.hpp"
#include "test_messages.pb.h"
#include "time/services/time_manager.hpp"
#include "time/types/clocks.hpp"

#include <act_ao/manual_active_object.hpp>
#include <act_os/clock.hpp>

#include <gtest/gtest.h>
#include <pb.h>
#include <pb_encode.h>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <format>
#include <numeric>
#include <optional>
#include <random>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace quadrille::datalink
{
namespace
{

    using std::chrono_literals::operator""s;
    using SendResult = DatalinkManager::SendResult;

    constexpr NodeId UNKNOWN_ID = 0x99;
    constexpr NodeId STRANGER_ID = 0xEE;
    constexpr NodeId NEW_GROUND_ID = 0xB2;
    constexpr Neighbour STRANGER_ADDRESS = 7;
    constexpr Neighbour SMALL_GROUND_ADDRESS = 9;
    constexpr std::uint32_t SECOND_START = 2;
    /** @brief The start number of a node a test makes by hand: held by no node of the fixture */
    constexpr std::uint32_t STRANGER_START = 0xE00;
    constexpr std::uint32_t VALUE = 7;
    constexpr std::size_t MESSAGES = 100;
    constexpr std::size_t FLIP_EVERY = 5;
    constexpr std::size_t GARBAGE_FRAMES = 200;
    constexpr std::uint32_t GARBAGE_SEED = 12345;
    constexpr std::uint8_t KIND_UNKNOWN = 0xFF;
    constexpr std::uint8_t NOT_AN_ENVELOPE = 0xFF;
    constexpr std::size_t STRANGER_TRIES = 10;
    constexpr std::size_t LINK_DOWN_SLOTS = 512;
    // From the hop to the ground back up to the last record received. When the gateway runs last,
    // it drops about every other frame it relays (its window to the ground is full), and those come
    // again after RELIABLE_RETRY: about RELIABLE_WINDOW / 2 records get through per RELIABLE_RETRY,
    // so the 400 records sent in the 4 s from the cut take about 13 s. 15 s holds in both orders;
    // measured: 1.35 s with the gateway before the ground, 11.05 s with it last.
    constexpr act::os::Clock::duration LINK_DOWN_DRAIN_BOUND = 15s;
    constexpr std::size_t START_BYTES = 4;
    constexpr unsigned BYTE_BITS = 8;
    // The hops flapping: each goes down or up after 1 to FLAP_MAX_TICKS ticks, drawn from
    // FLAP_SEED, for FLAP_TICKS ticks, a record sent every RECORD_EVERY_TICKS; each end loses one
    // frame in LOSE_ONE_IN of the kinds lost.
    constexpr std::uint32_t FLAP_SEED = 2026;
    constexpr int FLAP_MAX_TICKS = 60;
    constexpr int FLAP_TICKS = 1000;
    constexpr int RECORD_EVERY_TICKS = 2;
    constexpr std::uint32_t LOSE_ONE_IN = 10;
    constexpr std::array<LinkKind, 4> KINDS_LOST{
        LinkKind::DATA, LinkKind::ACK, LinkKind::DATA_NO_ACK, LinkKind::HELLO_ACK};
    // From the hops back up, with no loss, to the last record received.
    constexpr act::os::Clock::duration FLAP_DRAIN_BOUND = 30s;

    const Destination TO_GROUND = Destination::EveryNodeOf(NodeType::BACKEND);

    /** @brief A message of the tests sent with no acknowledgement */
    datalink_test_TestNoAck noAck(std::uint32_t value)
    {
        datalink_test_TestNoAck message = datalink_test_TestNoAck_init_zero;
        message.value = value;
        return message;
    }

    /** @brief A message of the tests sent with an acknowledgement */
    datalink_test_TestAcked acked(std::uint32_t value)
    {
        datalink_test_TestAcked message = datalink_test_TestAcked_init_zero;
        message.value = value;
        return message;
    }

    /** @brief A message of the tests sent through the reliable delivery */
    datalink_test_TestGround ground(std::uint32_t value)
    {
        datalink_test_TestGround message = datalink_test_TestGround_init_zero;
        message.value = value;
        return message;
    }

    /** @brief The values 0 to count - 1, in order */
    std::vector<std::uint32_t> upTo(std::size_t count)
    {
        std::vector<std::uint32_t> values(count);
        std::iota(values.begin(), values.end(), 0U);
        return values;
    }

    /** @brief The values, sorted */
    std::vector<std::uint32_t> sorted(std::vector<std::uint32_t> values)
    {
        std::ranges::sort(values);
        return values;
    }

    /** @brief A HELLO of a version, as a neighbour that starts sends it */
    std::vector<std::uint8_t> helloOf(std::uint8_t version, std::uint32_t start)
    {
        std::vector<std::uint8_t> frame{static_cast<std::uint8_t>(LinkKind::HELLO), version};
        for (std::size_t i = START_BYTES; i > 0; --i)
        {
            frame.push_back(static_cast<std::uint8_t>(start >> ((i - 1) * BYTE_BITS)));
        }
        return frame;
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

        std::vector<std::uint8_t> frame(FRAME_SIZE);
        frame.front() = static_cast<std::uint8_t>(LinkKind::DATA_NO_ACK);
        const std::size_t size = codec::encodeEnvelope(envelope, std::span(frame).subspan(1));
        EXPECT_GT(size, 0U);
        frame.resize(1 + size);
        return frame;
    }

    /** @brief The DATA_NO_ACK of the announcement of a node, of start FIRST_START */
    std::vector<std::uint8_t> announcementOf(NodeId node, datalink_NodeType type)
    {
        datalink_Announcement announcement = datalink_Announcement_init_zero;
        announcement.type = type;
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
    std::vector<std::uint8_t> groundRecordOf(std::uint32_t number,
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

    /** @brief Count the lines of a sink that hold a text */
    std::size_t countLines(const std::vector<std::string> &lines, std::string_view text)
    {
        return static_cast<std::size_t>(
            std::ranges::count_if(lines, [text](const std::string &line) {
                return line.find(text) != std::string::npos;
            }));
    }

    /** @brief GARBAGE_FRAMES frames of random bytes, of random sizes up to FRAME_SIZE */
    std::vector<std::vector<std::uint8_t>> garbageFrames()
    {
        // NOLINTNEXTLINE(cert-msc32-c,cert-msc51-cpp): a fixed seed, so that a failure comes again
        std::mt19937 random{GARBAGE_SEED};
        std::uniform_int_distribution<std::size_t> size{1, FRAME_SIZE};
        std::uniform_int_distribution<unsigned> byte{0, UINT8_MAX};
        std::vector<std::vector<std::uint8_t>> frames(GARBAGE_FRAMES);
        for (std::vector<std::uint8_t> &frame : frames)
        {
            frame.resize(size(random));
            std::ranges::generate(frame, [&] { return static_cast<std::uint8_t>(byte(random)); });
        }
        return frames;
    }

    /** @brief Writes down the messages of a type a watch gets */
    template <class TMessage>
    class MessageRecorder
    {
      public:
        explicit MessageRecorder(DatalinkManager &manager)
            : m_watch(manager.watchMessages<TMessage, &MessageRecorder::onMessage>(*this))
        {
        }

        // Written by the watch, even on a const recorder.
        mutable std::vector<std::uint32_t> values; ///< The values of the messages, in order
        mutable std::vector<NodeId> sources;       ///< The sources of the messages, in order

      private:
        void onMessage(NodeId source, const TMessage &message)
        {
            values.push_back(message.value);
            sources.push_back(source);
        }

        MessageWatch m_watch;
    };

    /** @brief Writes down the records of a type a ground watch takes, and answers as told */
    template <class TMessage>
    class GroundRecorder
    {
      public:
        explicit GroundRecorder(DatalinkManager &manager)
            : m_manager(manager),
              m_watch(manager.receiveReliable<TMessage, &GroundRecorder::onRecord>(
                  *this, m_streams.streams()))
        {
        }

        // Written by the watch, even on a const recorder.
        mutable std::deque<TakeResult> answers;    ///< The answers of the next calls; OK once empty
        mutable std::size_t calls{0};              ///< The calls of the watch
        mutable std::vector<std::uint32_t> values; ///< The values of the records taken, in order
        mutable std::vector<NodeId> sources;       ///< The sources of the records taken, in order

      private:
        TakeResult onRecord(NodeId source, const TMessage &message)
        {
            // The manager is used from the watch: its lock is not held.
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
        ReliableReceiverBuffers<DatalinkFixture::NODES> m_streams;
        ReliableReceiver m_watch;
    };

    /** @brief Writes down what a node watch is told, in order: "appeared d1", "lost d1" */
    class NodeRecorder
    {
      public:
        NodeRecorder(DatalinkManager &manager, NodeType type)
            : m_manager(manager),
              m_watch(
                  manager.watchNodes<&NodeRecorder::onAppeared, &NodeRecorder::onLost>(*this, type))
        {
        }

        /** @brief What the watch was told; written by the watch, even on a const recorder */
        mutable std::vector<std::string> events;

      private:
        void onAppeared(NodeId node)
        {
            // The manager is used from the watch: its lock is not held.
            EXPECT_TRUE(m_manager.typeOf(node).has_value());
            events.push_back(std::format("appeared {:x}", node));
        }

        void onLost(NodeId node)
        {
            EXPECT_TRUE(m_manager.typeOf(node).has_value());
            events.push_back(std::format("lost {:x}", node));
        }

        DatalinkManager &m_manager;
        NodeWatch m_watch;
    };

    /** @brief A watch whose method answers each TestAcked with a TestNoAck of the same value */
    class Echo
    {
      public:
        explicit Echo(DatalinkManager &manager)
            : m_manager(manager),
              m_watch(manager.watchMessages<datalink_test_TestAcked, &Echo::onMessage>(*this))
        {
        }

        std::vector<SendResult> replies; ///< What each send of the method returned

      private:
        void onMessage(NodeId source, const datalink_test_TestAcked &message)
        {
            EXPECT_EQ(m_manager.typeOf(source), NodeType::FLIGHT_CONTROLLER);
            replies.push_back(m_manager.send(Destination::ToNode(source), noAck(message.value)));
        }

        DatalinkManager &m_manager;
        MessageWatch m_watch;
    };

    /**
     * @brief Take the lock of a manager, and give it back: the mutex asserts if this thread holds
     *        it already
     * @param manager The manager; none takes nothing
     */
    void takeTheLock(const DatalinkManager *manager)
    {
        if (manager != nullptr)
        {
            static_cast<void>(manager->typeOf(UNKNOWN_ID));
        }
    }

    /** @brief A sink of logs that takes the lock of a manager, which fails the test if it is held
     */
    class LockCheckingSink : public diag::AbsLogSink
    {
      public:
        [[nodiscard]] StartResult start() override
        {
            return StartResult::OK;
        }

        void write(std::string_view line) override
        {
            takeTheLock(manager);
            lines.emplace_back(line);
        }

        const DatalinkManager *manager{nullptr}; ///< The manager whose lock is taken, once made
        std::vector<std::string> lines;          ///< The lines written
    };

    /** @brief A link that takes the lock of a manager at each frame sent or broadcast, then sends
     *         it, at each flush, and when its counts are read */
    class LockCheckingLink : public AbsLink
    {
      public:
        explicit LockCheckingLink(MemoryLink &link)
            : m_link(link)
        {
        }

        [[nodiscard]] StartResult start(AbsLinkListener &listener) override
        {
            return m_link.start(listener);
        }

        void stop() override
        {
            m_link.stop();
        }

        void receivePending() override
        {
            m_link.receivePending();
        }

        [[nodiscard]] SendResult send(Neighbour to, std::span<const std::uint8_t> frame) override
        {
            takeTheLock(manager);
            return m_link.send(to, frame);
        }

        [[nodiscard]] SendResult broadcast(std::span<const std::uint8_t> frame) override
        {
            takeTheLock(manager);
            return m_link.broadcast(frame);
        }

        [[nodiscard]] std::size_t flush() override
        {
            takeTheLock(manager);
            ++m_flushes;
            return m_link.flush();
        }

        [[nodiscard]] TransportCounters counters() const override
        {
            takeTheLock(manager);
            return m_link.counters();
        }

        /** @return How many times flush() was called */
        [[nodiscard]] std::size_t flushes() const
        {
            return m_flushes;
        }

        const DatalinkManager *manager{nullptr}; ///< The manager whose lock is taken, once made

      private:
        MemoryLink &m_link;
        std::size_t m_flushes{0};
    };

    /** @brief A link with no thread of its own, as Usart1Link: it keeps the frames its MemoryLink
     *         receives, tells its listener that they wait (onReceiveDue()), and gives them only in
     *         receivePending(), which takes the lock of a manager first */
    class PollingLink final : public AbsLink, private AbsLinkListener
    {
      public:
        explicit PollingLink(MemoryLink &link)
            : m_link(link)
        {
        }

        [[nodiscard]] StartResult start(AbsLinkListener &listener) override
        {
            m_listener = &listener;
            return m_link.start(*this);
        }

        void stop() override
        {
            m_link.stop();
            m_listener = nullptr;
        }

        void receivePending() override
        {
            takeTheLock(manager);
            ++m_receives;
            while (!m_waiting.empty() && m_listener != nullptr)
            {
                const auto [from, frame] = m_waiting.front();
                m_waiting.pop_front();
                m_listener->onFrame(from, frame);
            }
        }

        [[nodiscard]] SendResult send(Neighbour to, std::span<const std::uint8_t> frame) override
        {
            return m_link.send(to, frame);
        }

        [[nodiscard]] SendResult broadcast(std::span<const std::uint8_t> frame) override
        {
            return m_link.broadcast(frame);
        }

        [[nodiscard]] std::size_t flush() override
        {
            return m_link.flush();
        }

        [[nodiscard]] TransportCounters counters() const override
        {
            return m_link.counters();
        }

        /** @brief Tell the listener that frames wait, as the interrupt of a port does */
        void signal()
        {
            if (m_listener != nullptr)
            {
                m_listener->onReceiveDue();
            }
        }

        /** @return How many times receivePending() was called */
        [[nodiscard]] std::size_t receives() const
        {
            return m_receives;
        }

        /** @return The frames received and not given yet */
        [[nodiscard]] std::size_t waiting() const
        {
            return m_waiting.size();
        }

        const DatalinkManager *manager{nullptr}; ///< The manager whose lock is taken, once made

      private:
        /** @brief Keeps the frame, then tells the listener */
        void onFrame(Neighbour from, std::span<const std::uint8_t> frame) override
        {
            m_waiting.emplace_back(from, std::vector<std::uint8_t>(frame.begin(), frame.end()));
            signal();
        }

        /** @brief Never called: a MemoryLink gives its frames from inside a send */
        void onReceiveDue() override
        {
        }

        MemoryLink &m_link;
        AbsLinkListener *m_listener{nullptr};
        std::deque<std::pair<Neighbour, std::vector<std::uint8_t>>> m_waiting;
        std::size_t m_receives{0};
    };

    /** @brief A link that records, in order, each frame it sends or broadcasts and each flush, as
     *         "send", "broadcast" or "flush", then sends as a MemoryLink */
    class FlushRecordingLink : public AbsLink
    {
      public:
        explicit FlushRecordingLink(MemoryLink &link)
            : m_link(link)
        {
        }

        [[nodiscard]] StartResult start(AbsLinkListener &listener) override
        {
            return m_link.start(listener);
        }

        void stop() override
        {
            m_link.stop();
        }

        void receivePending() override
        {
            m_link.receivePending();
        }

        [[nodiscard]] SendResult send(Neighbour to, std::span<const std::uint8_t> frame) override
        {
            m_calls.emplace_back("send");
            return m_link.send(to, frame);
        }

        [[nodiscard]] SendResult broadcast(std::span<const std::uint8_t> frame) override
        {
            m_calls.emplace_back("broadcast");
            return m_link.broadcast(frame);
        }

        [[nodiscard]] std::size_t flush() override
        {
            m_calls.emplace_back("flush");
            return m_link.flush();
        }

        [[nodiscard]] TransportCounters counters() const override
        {
            return m_link.counters();
        }

        /** @return The calls so far, in order */
        [[nodiscard]] const std::vector<std::string> &calls() const
        {
            return m_calls;
        }

        /** @brief Forget the calls so far */
        void clear()
        {
            m_calls.clear();
        }

      private:
        MemoryLink &m_link;
        std::vector<std::string> m_calls;
    };

    /** @brief What a node did, in order: each start and stop of its links, and each frame a link
     *         broadcast, as "start 0" or "broadcast 0" */
    using StartEvents = std::vector<std::string>;

    /** @brief A link that records its starts, its stops and its broadcasts, and starts as told */
    class StartRecordingLink : public AbsLink
    {
      public:
        /**
         * @brief Constructor
         * @param events Where it records; must outlive the link
         * @param index The index of the link, in what it records
         * @param result What start() returns
         */
        StartRecordingLink(StartEvents &events, std::size_t index, StartResult result)
            : m_events(events),
              m_index(index),
              m_result(result)
        {
        }

        [[nodiscard]] StartResult start(AbsLinkListener & /*listener*/) override
        {
            m_events.push_back(std::format("start {}", m_index));
            return m_result;
        }

        void stop() override
        {
            m_events.push_back(std::format("stop {}", m_index));
        }

        void receivePending() override
        {
        }

        [[nodiscard]] SendResult send(Neighbour /*to*/,
                                      std::span<const std::uint8_t> /*frame*/) override
        {
            return SendResult::OK;
        }

        [[nodiscard]] SendResult broadcast(std::span<const std::uint8_t> /*frame*/) override
        {
            m_events.push_back(std::format("broadcast {}", m_index));
            return SendResult::OK;
        }

        [[nodiscard]] std::size_t flush() override
        {
            return 0;
        }

        [[nodiscard]] TransportCounters counters() const override
        {
            return {};
        }

      private:
        StartEvents &m_events;
        std::size_t m_index;
        StartResult m_result;
    };

    /** @brief A node of two StartRecordingLink; nothing is started */
    struct StartNode
    {
        /**
         * @brief Constructor
         * @param clocks The clocks of datalink and of the logs; must outlive the node
         * @param time The display offset of the node; must outlive the node
         * @param secondLinkResult What the start of the second link returns
         * @param window The window of the links
         */
        StartNode(time::Clocks clocks,
                  time::TimeManager &time,
                  AbsLink::StartResult secondLinkResult,
                  std::size_t window = MAX_IN_FLIGHT_PER_NEIGHBOUR)
            : diag(clocks, sink),
              thread(DatalinkManager::QUEUE_CAPACITY),
              first(events, 0, AbsLink::StartResult::OK),
              second(events, 1, secondLinkResult),
              configs{{{.link = &first, .timing = DatalinkFixture::TIMING, .window = window},
                       {.link = &second, .timing = DatalinkFixture::TIMING, .window = window}}},
              manager(clocks,
                      time,
                      diag,
                      thread,
                      configs,
                      {.id = DatalinkFixture::GROUND_ID,
                       .type = NodeType::BACKEND,
                       .start = DatalinkFixture::GROUND_START},
                      buffers.storage())
        {
        }

        StartEvents events;        ///< What the node did; outlives what records in it
        diag::CaptureLogSink sink; ///< The logs of the node
        diag::DiagManager diag;    ///< The diag of the node
        /** @brief The thread, run by the test; before the manager, which posts to it */
        act::ao::ManualActiveObject<DatalinkWakeUp> thread;
        StartRecordingLink first;  ///< Link 0
        StartRecordingLink second; ///< Link 1
        /** @brief Both links, for the manager */
        std::array<LinkConfig, 2> configs;
        /** @brief The memory of datalink */
        DatalinkBuffers<2,
                        DatalinkFixture::NODES,
                        DatalinkFixture::NEIGHBOURS,
                        DatalinkFixture::IN_FLIGHT>
            buffers;
        DatalinkManager manager; ///< The datalink of the node
    };

    /**
     * @brief Get the place of an event among the events
     * @param events What a node did
     * @param event The event looked for
     * @return Its first place; the count of the events when it is not among them
     */
    std::size_t placeOf(const StartEvents &events, std::string_view event)
    {
        return static_cast<std::size_t>(std::ranges::find(events, event) - events.begin());
    }

    /**
     * @brief Move the time until a watch has taken a count of records, at most a bound
     * @param advance Moves the time of the nodes, settling them
     * @param received The watch of the ground
     * @param count The records awaited
     * @param bound The longest wait
     * @return The time waited
     */
    template <class TAdvance>
    act::os::Clock::duration waitForRecords(
        TAdvance advance,
        const GroundRecorder<datalink_test_TestGround> &received,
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

    /**
     * @brief Send records at once, numbered from the count sent so far
     * @param sender The sender
     * @param sent The records numbered so far
     * @param count How many to send
     * @return The records numbered, those the sender kept added; one refused is not numbered
     */
    std::uint32_t sendRecords(OneOfTypeSender<datalink_test_TestGround> &sender,
                              std::uint32_t sent,
                              std::size_t count)
    {
        for (std::size_t i = 0; i < count; ++i)
        {
            sent += sender.send(ground(sent)) == ReliableSendResult::OK ? 1U : 0U;
        }
        return sent;
    }

    /**
     * @brief Send a record per tick for a time, numbered from the count sent so far
     * @param advance Moves the time of the nodes, settling them
     * @param sender The sender
     * @param sent The records numbered so far
     * @param duration How long
     * @return The records numbered, those the sender kept added
     */
    template <class TAdvance>
    std::uint32_t sendEachTick(TAdvance advance,
                               OneOfTypeSender<datalink_test_TestGround> &sender,
                               std::uint32_t sent,
                               act::os::Clock::duration duration)
    {
        for (act::os::Clock::duration elapsed{}; elapsed < duration; elapsed += TICK_PERIOD)
        {
            sent = sendRecords(sender, sent, 1);
            advance(TICK_PERIOD);
        }
        return sent;
    }

    /** @brief The two ends of a hop */
    using Hop = std::array<MemoryLink *, 2>;

    /** @brief Set both ends of a hop down, losing every frame, or up */
    void setHopDown(const Hop &hop, bool down)
    {
        for (MemoryLink *end : hop)
        {
            end->setDown(down);
        }
    }

    /** @brief Make each end of the hops lose at random one frame in LOSE_ONE_IN of KINDS_LOST,
     *         each end from its own seed; or lose none */
    void loseOnHops(std::span<const Hop> hops, bool lose)
    {
        std::uint32_t seed = FLAP_SEED;
        for (const Hop &hop : hops)
        {
            for (MemoryLink *end : hop)
            {
                end->loseAtRandom(lose ? std::span<const LinkKind>(KINDS_LOST)
                                       : std::span<const LinkKind>(),
                                  lose ? LOSE_ONE_IN : 0,
                                  ++seed);
            }
        }
    }

    /** @brief What flapTheHops() did */
    struct FlapRun
    {
        std::uint32_t sent{0}; ///< The records numbered, from 0
        std::size_t flaps{0};  ///< The times a hop went down or up
    };

    /**
     * @brief For FLAP_TICKS ticks, send a record every RECORD_EVERY_TICKS, while each hop goes
     *        down or up after 1 to FLAP_MAX_TICKS ticks, drawn from FLAP_SEED
     * @param advance Moves the time of the nodes, settling them
     * @param sender The sender of the drone
     * @param hops The hops, each flapping on its own
     * @return What was sent, and how many times the hops flapped
     */
    template <class TAdvance>
    FlapRun flapTheHops(TAdvance advance,
                        OneOfTypeSender<datalink_test_TestGround> &sender,
                        const std::array<Hop, 2> &hops)
    {
        FlapRun run;
        // NOLINTNEXTLINE(cert-msc32-c,cert-msc51-cpp): a fixed seed, so that a failure comes again
        std::mt19937 random{FLAP_SEED};
        std::uniform_int_distribution<int> flapTicks{1, FLAP_MAX_TICKS};
        std::array<int, 2> untilFlap{flapTicks(random), flapTicks(random)};
        std::array<bool, 2> down{false, false};
        for (int tick = 0; tick < FLAP_TICKS; ++tick)
        {
            if (tick % RECORD_EVERY_TICKS == 0)
            {
                run.sent = sendRecords(sender, run.sent, 1);
            }
            for (std::size_t hop = 0; hop < hops.size(); ++hop)
            {
                if (--untilFlap.at(hop) == 0)
                {
                    down.at(hop) = !down.at(hop);
                    setHopDown(hops.at(hop), down.at(hop));
                    untilFlap.at(hop) = flapTicks(random);
                    ++run.flaps;
                }
            }
            advance(TICK_PERIOD);
        }
        return run;
    }

    /** @brief What loseTheHopToTheGround() saw */
    struct LinkDownRun
    {
        std::uint32_t sent{0};            ///< The records sent, numbered from 0
        std::size_t refused{0};           ///< The sends the sender refused
        act::os::Clock::duration drain{}; ///< From the hop back up to the last record received
    };

    /**
     * @brief Send a record per tick for 1 s, then 3 s with the hop to the ground down, then 1 s
     *        with it up again; then move the time until every record is received, at most
     *        LINK_DOWN_DRAIN_BOUND past the hop back up
     * @param advance Moves the time of the nodes, settling them
     * @param sender The sender of the drone
     * @param hop The two ends of the hop to the ground
     * @param received The watch of the ground
     * @return What was sent, and how long the backlog took to drain
     */
    template <class TAdvance>
    LinkDownRun loseTheHopToTheGround(TAdvance advance,
                                      OneOfTypeSender<datalink_test_TestGround> &sender,
                                      std::array<MemoryLink *, 2> hop,
                                      const GroundRecorder<datalink_test_TestGround> &received)
    {
        LinkDownRun run;
        const auto sendFor = [&](act::os::Clock::duration duration) {
            for (act::os::Clock::duration elapsed{}; elapsed < duration; elapsed += TICK_PERIOD)
            {
                run.refused += sender.send(ground(run.sent++)) == ReliableSendResult::OK ? 0 : 1;
                advance(TICK_PERIOD);
            }
        };
        const auto setDown = [&hop](bool down) {
            for (MemoryLink *end : hop)
            {
                end->setDown(down);
            }
        };
        sendFor(1s);
        setDown(true);
        sendFor(3s);
        setDown(false);
        sendFor(1s);
        run.drain = 1s;
        while (received.values.size() < run.sent && run.drain <= LINK_DOWN_DRAIN_BOUND)
        {
            advance(TICK_PERIOD);
            run.drain += TICK_PERIOD;
        }
        return run;
    }

    TEST_F(DatalinkFixture, ATypedMessageReachesItsWatch)
    {
        const MessageRecorder<datalink_test_TestNoAck> received{m_ground.manager};
        const MessageRecorder<datalink_test_TestAcked> droneReceived{m_drone.manager};
        advance(ANNOUNCE_PERIOD);

        EXPECT_EQ(m_drone.manager.send(TO_GROUND, noAck(VALUE)), SendResult::OK);
        EXPECT_EQ(m_ground.manager.send(Destination::ToNode(DRONE_ID), acked(VALUE + 1)),
                  SendResult::OK);
        settle();

        EXPECT_EQ(received.values, (std::vector<std::uint32_t>{VALUE}));
        EXPECT_EQ(received.sources, (std::vector<NodeId>{DRONE_ID}));
        EXPECT_EQ(droneReceived.values, (std::vector<std::uint32_t>{VALUE + 1}));
        EXPECT_EQ(droneReceived.sources, (std::vector<NodeId>{GROUND_ID}));
    }

    TEST_F(DatalinkFixture, AnAckedMessageLostOnceIsDeliveredOnce)
    {
        const MessageRecorder<datalink_test_TestAcked> received{m_ground.manager};
        advance(ANNOUNCE_PERIOD);
        const std::size_t sentBefore = m_drone.link().countSent(LinkKind::DATA);

        // The DATA is lost: its link layer sends it again.
        m_drone.link().dropNext(1, LinkKind::DATA);
        EXPECT_EQ(m_drone.manager.send(TO_GROUND, acked(1)), SendResult::OK);
        settle();
        EXPECT_TRUE(received.values.empty());
        advance(TIMING.ackTimeout + TICK_PERIOD);
        EXPECT_EQ(received.values, (std::vector<std::uint32_t>{1}));

        // Its ACK is lost: the DATA comes again, and is not given twice.
        m_ground.link().dropNext(1, LinkKind::ACK);
        EXPECT_EQ(m_drone.manager.send(TO_GROUND, acked(2)), SendResult::OK);
        settle();
        advance(1s);

        EXPECT_EQ(received.values, (std::vector<std::uint32_t>{1, 2}));
        EXPECT_EQ(m_drone.link().countSent(LinkKind::DATA) - sentBefore, 4U);
        EXPECT_EQ(m_ground.manager.counters().link.at(0).duplicates, 1U);
    }

    TEST_F(DatalinkFixture, ANoAckMessageLostIsNotSentAgain)
    {
        const MessageRecorder<datalink_test_TestNoAck> received{m_ground.manager};
        advance(ANNOUNCE_PERIOD);
        const std::size_t sentBefore = m_drone.link().countSent(LinkKind::DATA_NO_ACK);

        m_drone.link().dropNext(1, LinkKind::DATA_NO_ACK);
        EXPECT_EQ(m_drone.manager.send(TO_GROUND, noAck(VALUE)), SendResult::OK);
        settle();
        // Only the message went out as a DATA_NO_ACK: it is the one lost.
        EXPECT_EQ(m_drone.link().countSent(LinkKind::DATA_NO_ACK), sentBefore + 1);
        advance(1s);

        EXPECT_TRUE(received.values.empty());
        EXPECT_EQ(m_drone.link().countSent(LinkKind::DATA), 0U);
    }

    TEST_F(DatalinkFixture, SendReturnsUnknownNodeForANodeNotInTheTable)
    {
        const MessageRecorder<datalink_test_TestAcked> received{m_ground.manager};

        EXPECT_EQ(m_drone.manager.send(Destination::ToNode(UNKNOWN_ID), acked(VALUE)),
                  SendResult::UNKNOWN_NODE);
        EXPECT_EQ(m_drone.manager.send(Destination::ToNode(GROUND_ID), noAck(VALUE)),
                  SendResult::UNKNOWN_NODE);

        advance(ANNOUNCE_PERIOD);
        EXPECT_EQ(m_drone.manager.send(Destination::ToNode(UNKNOWN_ID), acked(VALUE)),
                  SendResult::UNKNOWN_NODE);
        EXPECT_EQ(m_drone.manager.send(Destination::ToNode(GROUND_ID), acked(VALUE)),
                  SendResult::OK);
        settle();
        EXPECT_EQ(received.values, (std::vector<std::uint32_t>{VALUE}));
    }

    TEST_F(DatalinkFixture, SendReturnsTooLargeForAMessageLargerThanThePayload)
    {
        datalink_test_TestLarge large = datalink_test_TestLarge_init_zero;
        large.data.size = PAYLOAD_SIZE;
        EXPECT_EQ(m_drone.manager.send(TO_GROUND, large), SendResult::TOO_LARGE);

        // The tag and the length of the bytes fit with them.
        constexpr std::size_t FITS = PAYLOAD_SIZE - 3;
        large.data.size = FITS;
        EXPECT_EQ(m_drone.manager.send(TO_GROUND, large), SendResult::OK);
    }

    TEST_F(DatalinkFixture, ThreeManagersRelayThroughTheMiddleOne)
    {
        connectThroughGateway();
        const MessageRecorder<datalink_test_TestAcked> received{m_ground.manager};
        const MessageRecorder<datalink_test_TestNoAck> droneReceived{m_drone.manager};
        advance(2 * ANNOUNCE_PERIOD);

        EXPECT_EQ(m_drone.manager.typeOf(GROUND_ID), NodeType::BACKEND);
        EXPECT_EQ(m_drone.manager.typeOf(GATEWAY_ID), NodeType::GATEWAY);
        EXPECT_EQ(m_ground.manager.typeOf(DRONE_ID), NodeType::FLIGHT_CONTROLLER);

        EXPECT_EQ(m_drone.manager.send(TO_GROUND, acked(VALUE)), SendResult::OK);
        EXPECT_EQ(m_ground.manager.send(Destination::ToNode(DRONE_ID), noAck(VALUE + 1)),
                  SendResult::OK);
        settle();

        EXPECT_EQ(received.values, (std::vector<std::uint32_t>{VALUE}));
        EXPECT_EQ(received.sources, (std::vector<NodeId>{DRONE_ID}));
        EXPECT_EQ(droneReceived.values, (std::vector<std::uint32_t>{VALUE + 1}));
        EXPECT_EQ(droneReceived.sources, (std::vector<NodeId>{GROUND_ID}));
        // The drone and the ground are not neighbours: they reach each other through the gateway.
        EXPECT_EQ(m_ground.link().countSent(LinkKind::HELLO_ACK),
                  m_gateway.link(1).countSent(LinkKind::HELLO));
    }

    TEST_F(DatalinkFixture, ANodeRestartedBehindARelayIsLoggedAsRestarted)
    {
        connectThroughGateway();
        const NodeRecorder groundSeen{m_ground.manager, NodeType::FLIGHT_CONTROLLER};
        advance(2 * ANNOUNCE_PERIOD);
        ASSERT_EQ(groundSeen.events, (std::vector<std::string>{"appeared d1"}));

        // The drone starts again, with another start number, before the ground loses it.
        m_drone.manager.stop();
        DroneNode newDrone{
            m_clocks,
            m_time,
            {.id = DRONE_ID, .type = NodeType::FLIGHT_CONTROLLER, .start = SECOND_START},
            {{{.address = DRONE_ADDRESS}}}};
        MemoryLink::Connect(newDrone.link(), m_gateway.link(0));
        ASSERT_TRUE(newDrone.start());
        settleAlso(newDrone.thread);
        advance(ANNOUNCE_PERIOD);

        EXPECT_EQ(groundSeen.events,
                  (std::vector<std::string>{"appeared d1", "lost d1", "appeared d1"}));
        EXPECT_EQ(countLines(m_ground.sink.lines,
                             " INFO datalink: node restarted: flight-controller 00000000000000d1"),
                  1U);
        EXPECT_EQ(countLines(m_ground.sink.lines, "node lost"), 0U);
        newDrone.manager.stop();
    }

    TEST_F(DatalinkFixture, AGarbageFrameIsDroppedAndCounted)
    {
        const MessageRecorder<datalink_test_TestNoAck> received{m_ground.manager};
        const MessageRecorder<datalink_test_TestAcked> receivedAcked{m_ground.manager};
        const NodeRecorder groundSeen{m_ground.manager, NodeType::FLIGHT_CONTROLLER};
        advance(ANNOUNCE_PERIOD);
        const DatalinkCounters before = m_ground.manager.counters();

        for (const std::vector<std::uint8_t> &frame : garbageFrames())
        {
            m_ground.link().inject(STRANGER_ADDRESS, frame);
            advance(TICK_PERIOD);
        }

        EXPECT_TRUE(received.values.empty());
        EXPECT_TRUE(receivedAcked.values.empty());
        EXPECT_EQ(groundSeen.events, (std::vector<std::string>{"appeared d1"}));
        EXPECT_GT(m_ground.manager.counters().link.at(0).malformed, before.link.at(0).malformed);

        // The drone still reaches the ground.
        EXPECT_EQ(m_drone.manager.send(TO_GROUND, noAck(VALUE)), SendResult::OK);
        settle();
        EXPECT_EQ(received.values, (std::vector<std::uint32_t>{VALUE}));
    }

    TEST_F(DatalinkFixture, EachBadFrameIsCountedByTheLayerThatCatchesIt)
    {
        const MessageRecorder<datalink_test_TestNoAck> received{m_ground.manager};
        advance(ANNOUNCE_PERIOD);
        const DatalinkCounters before = m_ground.manager.counters();

        // A kind no version knows, a frame longer than FRAME_SIZE, an envelope that does not
        // decode.
        m_ground.link().inject(STRANGER_ADDRESS, std::vector<std::uint8_t>{KIND_UNKNOWN, 1, 2});
        m_ground.link().inject(STRANGER_ADDRESS, std::vector<std::uint8_t>(FRAME_SIZE + 1, 0));
        m_ground.link().inject(
            DRONE_ADDRESS,
            std::vector<std::uint8_t>{static_cast<std::uint8_t>(LinkKind::DATA_NO_ACK),
                                      NOT_AN_ENVELOPE,
                                      NOT_AN_ENVELOPE,
                                      NOT_AN_ENVELOPE});
        advance(TICK_PERIOD);

        const DatalinkCounters after = m_ground.manager.counters();
        EXPECT_EQ(after.link.at(0).malformed, before.link.at(0).malformed + 1);
        EXPECT_EQ(after.transport.at(0).droppedOversize,
                  before.transport.at(0).droppedOversize + 1);
        EXPECT_EQ(after.node.malformed, before.node.malformed + 1);
        EXPECT_TRUE(received.values.empty());
    }

    TEST_F(DatalinkFixture, ABitFlippedOnAByteStreamIsCaughtAndRetried)
    {
        m_drone.link().setFramed(true);
        m_ground.link().setFramed(true);
        m_drone.link().flipBitEvery(FLIP_EVERY);
        m_ground.link().flipBitEvery(FLIP_EVERY);
        const MessageRecorder<datalink_test_TestAcked> received{m_ground.manager};
        advance(2 * ANNOUNCE_PERIOD);

        std::size_t refused = 0;
        for (std::uint32_t i = 0; i < MESSAGES; ++i)
        {
            refused += m_drone.manager.send(TO_GROUND, acked(i)) == SendResult::OK ? 0 : 1;
            advance(TICK_PERIOD);
        }
        advance(1s);

        EXPECT_EQ(refused, 0U);
        EXPECT_EQ(sorted(received.values), upTo(MESSAGES));
        EXPECT_GT(m_ground.manager.counters().transport.at(0).droppedCrc, 0U);
        EXPECT_GT(m_drone.manager.counters().transport.at(0).droppedCrc, 0U);
    }

    TEST_F(DatalinkFixture, APayloadThatDoesNotDecodeIsCountedNotLogged)
    {
        const MessageRecorder<datalink_test_TestNoAck> messages{m_ground.manager};
        const GroundRecorder<datalink_test_TestGround> records{m_ground.manager};
        // Its sender is what reads the acknowledgements at the drone.
        ReliableSenderBuffers<1, 1> senderBuffers;
        const ReliableSender<datalink_test_TestGround> sender{m_drone.manager,
                                                              senderBuffers.storage()};
        advance(ANNOUNCE_PERIOD);
        const std::size_t groundLines = m_ground.sink.lines.size();
        const std::size_t droneLines = m_drone.sink.lines.size();
        const std::uint32_t groundBefore = m_ground.manager.counters().node.malformed;
        const std::uint32_t droneBefore = m_drone.manager.counters().node.malformed;
        constexpr std::array<std::uint8_t, 3> BAD{NOT_AN_ENVELOPE,
                                                  NOT_AN_ENVELOPE,
                                                  NOT_AN_ENVELOPE};
        constexpr std::uint32_t TEST_NO_ACK_ID =
            nanopb::MessageDescriptor<datalink_test_TestNoAck>::msgid();
        constexpr std::uint32_t TEST_GROUND_ID =
            nanopb::MessageDescriptor<datalink_test_TestGround>::msgid();

        // At the ground, per try: a watched message, a record for a watch, a record itself bad.
        for (std::uint32_t i = 1; i <= STRANGER_TRIES; ++i)
        {
            m_ground.link().inject(DRONE_ADDRESS,
                                   dataNoAckOf(DRONE_ID, GROUND_ID, TEST_NO_ACK_ID, BAD));
            m_ground.link().inject(DRONE_ADDRESS, groundRecordOf(i, TEST_GROUND_ID, BAD));
            m_ground.link().inject(DRONE_ADDRESS,
                                   dataNoAckOf(DRONE_ID, GROUND_ID, RELIABLE_RECORD_ID, BAD));
            advance(TICK_PERIOD);
        }
        // At the drone: an acknowledgement of the backend that does not decode.
        m_drone.link().inject(GROUND_ADDRESS,
                              dataNoAckOf(GROUND_ID, DRONE_ID, RELIABLE_ACK_ID, BAD));
        advance(TICK_PERIOD);

        EXPECT_EQ(m_ground.manager.counters().node.malformed, groundBefore + (3 * STRANGER_TRIES));
        EXPECT_EQ(m_drone.manager.counters().node.malformed, droneBefore + 1);
        EXPECT_TRUE(messages.values.empty());
        EXPECT_TRUE(records.values.empty());
        EXPECT_EQ(m_ground.sink.lines.size(), groundLines);
        EXPECT_EQ(m_drone.sink.lines.size(), droneLines);
    }

    TEST_F(DatalinkFixture, ANodeOfAnotherVersionIsRefusedAndLoggedOnce)
    {
        advance(ANNOUNCE_PERIOD);
        constexpr std::uint8_t OTHER_VERSION = PROTOCOL_VERSION + 1;

        for (std::size_t i = 0; i < STRANGER_TRIES; ++i)
        {
            m_ground.link().inject(STRANGER_ADDRESS, helloOf(OTHER_VERSION, 1));
            m_ground.link().inject(STRANGER_ADDRESS,
                                   announcementOf(STRANGER_ID, datalink_NodeType_GATEWAY));
            advance(TICK_PERIOD);
        }

        EXPECT_EQ(countLines(m_ground.sink.lines, " WARN datalink: neighbour"), 1U);
        EXPECT_EQ(
            countLines(
                m_ground.sink.lines,
                std::format("speaks version {}, not {}: refused", OTHER_VERSION, PROTOCOL_VERSION)),
            1U);
        EXPECT_EQ(m_ground.manager.counters().link.at(0).incompatible, 1U);
        EXPECT_FALSE(m_ground.manager.typeOf(STRANGER_ID).has_value());
        EXPECT_EQ(m_ground.manager.typeOf(DRONE_ID), NodeType::FLIGHT_CONTROLLER);
    }

    TEST_F(DatalinkFixture, AReliableRecordReachesItsWatch)
    {
        const GroundRecorder<datalink_test_TestGround> received{m_ground.manager};
        ReliableSenderBuffers<1, 1> slots;
        OneOfTypeSender<datalink_test_TestGround> sender{m_drone.manager,
                                                         NodeType::BACKEND,
                                                         slots.storage()};

        EXPECT_EQ(sender.send(ground(1)), ReliableSendResult::OK);
        EXPECT_EQ(sender.send(ground(2)), ReliableSendResult::FULL);
        advance(ANNOUNCE_PERIOD);
        EXPECT_EQ(received.values, (std::vector<std::uint32_t>{1}));
        EXPECT_EQ(received.sources, (std::vector<NodeId>{DRONE_ID}));

        // Acknowledged: its place is free.
        advance(RELIABLE_ACK_PERIOD);
        EXPECT_EQ(sender.send(ground(3)), ReliableSendResult::OK);
        settle();
        EXPECT_EQ(received.values, (std::vector<std::uint32_t>{1, 3}));
        advance(2 * RELIABLE_RETRY);
        EXPECT_EQ(received.calls, 2U);
        EXPECT_EQ(sender.counters().refusedFull, 1U);
    }

    TEST_F(DatalinkFixture, ALinkDownForAFewSecondsLosesNoReliableRecord)
    {
        connectThroughGateway();
        const GroundRecorder<datalink_test_TestGround> received{m_ground.manager};
        ReliableSenderBuffers<1, LINK_DOWN_SLOTS> slots;
        OneOfTypeSender<datalink_test_TestGround> sender{m_drone.manager,
                                                         NodeType::BACKEND,
                                                         slots.storage()};
        advance(2 * ANNOUNCE_PERIOD);
        ASSERT_EQ(m_drone.manager.typeOf(GROUND_ID), NodeType::BACKEND);

        const LinkDownRun run =
            loseTheHopToTheGround([this](act::os::Clock::duration duration) { advance(duration); },
                                  sender,
                                  {&m_gateway.link(1), &m_ground.link()},
                                  received);

        EXPECT_EQ(run.refused, 0U);
        EXPECT_LE(run.drain, LINK_DOWN_DRAIN_BOUND);
        EXPECT_EQ(sorted(received.values), upTo(run.sent));
        EXPECT_EQ(sender.counters().refusedFull, 0U);
    }

    TEST_F(DatalinkFixture, ALinkDownLosesNoReliableRecordWhenTheGatewayRunsLast)
    {
        // The gateway takes the next DATA of the drone before the ACKs of the ground: its window
        // to the ground is full, and it drops what it cannot forward, counted (linkRefused).
        m_threads = {&m_drone.thread, &m_ground.thread, &m_gateway.thread};
        connectThroughGateway();
        const GroundRecorder<datalink_test_TestGround> received{m_ground.manager};
        ReliableSenderBuffers<1, LINK_DOWN_SLOTS> slots;
        OneOfTypeSender<datalink_test_TestGround> sender{m_drone.manager,
                                                         NodeType::BACKEND,
                                                         slots.storage()};
        advance(2 * ANNOUNCE_PERIOD);
        ASSERT_EQ(m_drone.manager.typeOf(GROUND_ID), NodeType::BACKEND);

        const LinkDownRun run =
            loseTheHopToTheGround([this](act::os::Clock::duration duration) { advance(duration); },
                                  sender,
                                  {&m_gateway.link(1), &m_ground.link()},
                                  received);

        EXPECT_EQ(run.refused, 0U);
        EXPECT_LE(run.drain, LINK_DOWN_DRAIN_BOUND);
        EXPECT_EQ(sorted(received.values), upTo(run.sent));
        EXPECT_EQ(sender.counters().refusedFull, 0U);
        EXPECT_GT(m_gateway.manager.counters().node.linkRefused, 0U);
    }

    TEST_F(DatalinkFixture, AGatewayRestartedMidStreamDeliversEachReliableRecordOnce)
    {
        connectThroughGateway();
        const GroundRecorder<datalink_test_TestGround> received{m_ground.manager};
        ReliableSenderBuffers<1, LINK_DOWN_SLOTS> slots;
        OneOfTypeSender<datalink_test_TestGround> sender{m_drone.manager,
                                                         NodeType::BACKEND,
                                                         slots.storage()};
        const auto advanceBy = [this](act::os::Clock::duration duration) { advance(duration); };
        advance(2 * ANNOUNCE_PERIOD);
        ASSERT_EQ(m_drone.manager.typeOf(GROUND_ID), NodeType::BACKEND);
        std::uint32_t sent = sendEachTick(advanceBy, sender, 0, 1s);

        // Frames in flight on both hops: the drone and the gateway run, not the ground. The drone
        // has its DATA in flight to the gateway, the gateway its own to the ground, whose queue
        // holds them.
        sent = sendRecords(sender, sent, MAX_IN_FLIGHT_PER_NEIGHBOUR);
        ASSERT_TRUE(m_drone.thread.runOne() && m_gateway.thread.runOne() &&
                    m_ground.thread.pending() > 0);

        // The gateway restarts, with another start number, before the ground runs.
        m_gateway.manager.stop();
        GatewayNode newGateway{m_clocks,
                               m_time,
                               {.id = GATEWAY_ID, .type = NodeType::GATEWAY, .start = SECOND_START},
                               {{{.address = GROUND_ADDRESS}, {.address = GATEWAY_GROUND_SIDE}}}};
        MemoryLink::Connect(m_drone.link(), newGateway.link(0));
        MemoryLink::Connect(newGateway.link(1), m_ground.link());
        ASSERT_TRUE(newGateway.start());
        settleAlso(newGateway.thread);
        sent = sendEachTick(advanceBy, sender, sent, 2s);

        EXPECT_LE(waitForRecords(advanceBy, received, sent, LINK_DOWN_DRAIN_BOUND),
                  LINK_DOWN_DRAIN_BOUND);
        // Any record sent again comes before RELIABLE_RETRY: none is taken twice.
        advance(2 * RELIABLE_RETRY);
        EXPECT_EQ(sorted(received.values), upTo(sent));
        EXPECT_EQ(received.calls, sent);
        newGateway.manager.stop();
    }

    TEST_F(DatalinkFixture, BothHopsFlappingWithRandomLossesDeliverEachReliableRecordOnce)
    {
        connectThroughGateway();
        const GroundRecorder<datalink_test_TestGround> received{m_ground.manager};
        ReliableSenderBuffers<1, LINK_DOWN_SLOTS> slots;
        OneOfTypeSender<datalink_test_TestGround> sender{m_drone.manager,
                                                         NodeType::BACKEND,
                                                         slots.storage()};
        const auto advanceBy = [this](act::os::Clock::duration duration) { advance(duration); };
        advance(2 * ANNOUNCE_PERIOD);
        ASSERT_EQ(m_drone.manager.typeOf(GROUND_ID), NodeType::BACKEND);

        // Hop 0 is drone - gateway, hop 1 gateway - ground.
        const std::array<Hop, 2> hops{
            {{&m_drone.link(), &m_gateway.link(0)}, {&m_gateway.link(1), &m_ground.link()}}};
        loseOnHops(hops, true);
        const FlapRun run = flapTheHops(advanceBy, sender, hops);
        ASSERT_GT(run.flaps, 4U);

        // The hops up, with no loss: every record held reaches the ground.
        for (const Hop &hop : hops)
        {
            setHopDown(hop, false);
        }
        loseOnHops(hops, false);
        EXPECT_LE(waitForRecords(advanceBy, received, run.sent, FLAP_DRAIN_BOUND),
                  FLAP_DRAIN_BOUND);
        advance(2 * RELIABLE_RETRY);
        EXPECT_EQ(sorted(received.values), upTo(run.sent));
        EXPECT_EQ(received.calls, run.sent);
    }

    TEST_F(DatalinkFixture, AnAckedSendIntoAWindowFullOfReliableRecordsIsDroppedThoughSendIsOk)
    {
        // As built (R21): the reliable delivery fills the window of the first hop, which is normal
        // while it drains a backlog; an ACKED message sent then is refused by the link layer, and
        // dropped and counted by the node layer, though send() answered OK. Back-pressure at the
        // origin is an open question of the owner: the Risks of
        // docs/architecture/components/datalink.md.
        const MessageRecorder<datalink_test_TestAcked> ackedReceived{m_ground.manager};
        const GroundRecorder<datalink_test_TestGround> groundReceived{m_ground.manager};
        constexpr std::size_t SLOT_COUNT = 2 * MAX_IN_FLIGHT_PER_NEIGHBOUR;
        ReliableSenderBuffers<1, SLOT_COUNT> slots;
        OneOfTypeSender<datalink_test_TestGround> sender{m_drone.manager,
                                                         NodeType::BACKEND,
                                                         slots.storage()};
        advance(ANNOUNCE_PERIOD);
        ASSERT_EQ(sendRecords(sender, 0, SLOT_COUNT), SLOT_COUNT);
        // The drone alone runs: its window to the ground fills, and no ACK comes back yet.
        ASSERT_TRUE(m_drone.thread.runOne());
        ASSERT_EQ(m_drone.manager.counters().link.at(0).refusedWindowFull, 0U);

        EXPECT_EQ(m_drone.manager.send(TO_GROUND, acked(VALUE)), SendResult::OK);
        ASSERT_TRUE(m_drone.thread.runOne());
        const DatalinkCounters counters = m_drone.manager.counters();
        EXPECT_EQ(counters.node.linkRefused, 1U);
        EXPECT_EQ(counters.link.at(0).refusedWindowFull, 1U);

        advance(RELIABLE_RETRY);
        EXPECT_TRUE(ackedReceived.values.empty());
        EXPECT_EQ(sorted(groundReceived.values), upTo(SLOT_COUNT));
    }

    TEST_F(DatalinkFixture, TheReliableRecordsReachANewBackend)
    {
        const GroundRecorder<datalink_test_TestGround> oldReceived{m_ground.manager};
        constexpr std::size_t SLOT_COUNT = 4;
        ReliableSenderBuffers<1, SLOT_COUNT> slots;
        OneOfTypeSender<datalink_test_TestGround> sender{m_drone.manager,
                                                         NodeType::BACKEND,
                                                         slots.storage()};
        advance(ANNOUNCE_PERIOD);
        ASSERT_EQ(sender.send(ground(1)), ReliableSendResult::OK);
        advance(RELIABLE_ACK_PERIOD + TICK_PERIOD);
        ASSERT_EQ(oldReceived.values, (std::vector<std::uint32_t>{1}));

        // The ground stops; the records are kept for the next backend.
        m_ground.manager.stop();
        ASSERT_EQ(sender.send(ground(2)), ReliableSendResult::OK);
        ASSERT_EQ(sender.send(ground(3)), ReliableSendResult::OK);
        advance(ANNOUNCE_PERIOD);

        GroundNode newGround{
            m_clocks,
            m_time,
            {.id = NEW_GROUND_ID, .type = NodeType::BACKEND, .start = SECOND_START},
            {{{.address = GROUND_ADDRESS}}}};
        MemoryLink::Connect(m_drone.link(), newGround.link());
        const GroundRecorder<datalink_test_TestGround> newReceived{newGround.manager};
        ASSERT_TRUE(newGround.start());
        settleAlso(newGround.thread);
        advance(LOST_AFTER + ANNOUNCE_PERIOD + RELIABLE_RETRY);

        EXPECT_EQ(sorted(newReceived.values), (std::vector<std::uint32_t>{2, 3}));
        EXPECT_EQ(newReceived.calls, 2U);
        EXPECT_EQ(oldReceived.values, (std::vector<std::uint32_t>{1}));
        // Every record is acknowledged: the places are free.
        for (std::size_t i = 0; i < SLOT_COUNT; ++i)
        {
            EXPECT_EQ(sender.send(ground(VALUE)), ReliableSendResult::OK);
        }
        newGround.manager.stop();
    }

    TEST_F(DatalinkFixture, AReliableRecordNobodyWatchesIsDeliveredOnceAWatchIsMade)
    {
        ReliableSenderBuffers<1, 1> slots;
        OneOfTypeSender<datalink_test_TestGround> sender{m_drone.manager,
                                                         NodeType::BACKEND,
                                                         slots.storage()};
        advance(ANNOUNCE_PERIOD);

        ASSERT_EQ(sender.send(ground(VALUE)), ReliableSendResult::OK);
        advance(2 * RELIABLE_RETRY);
        // Not acknowledged: still held.
        EXPECT_EQ(sender.send(ground(VALUE + 1)), ReliableSendResult::FULL);

        const GroundRecorder<datalink_test_TestGround> received{m_ground.manager};
        advance(RELIABLE_RETRY + TICK_PERIOD);
        EXPECT_EQ(received.values, (std::vector<std::uint32_t>{VALUE}));

        advance(2 * RELIABLE_RETRY);
        EXPECT_EQ(received.calls, 1U);
        EXPECT_EQ(sender.send(ground(VALUE + 1)), ReliableSendResult::OK);
    }

    TEST_F(DatalinkFixture, ANodeIgnoredForAFullTableIsLoggedOnce)
    {
        constexpr NodeId FIRST_ID = 0xE1;
        constexpr NodeId SECOND_ID = 0xE2;
        constexpr NodeId SMALL_GROUND_ID = 0xB3;
        TestNode<1, 1> smallGround{
            m_clocks,
            m_time,
            {.id = SMALL_GROUND_ID, .type = NodeType::BACKEND, .start = EXTRA_START},
            {{{.address = SMALL_GROUND_ADDRESS}}}};
        ASSERT_TRUE(smallGround.start());
        settleAlso(smallGround.thread);
        // Two nodes, each with a start of its own.
        smallGround.link().inject(STRANGER_ADDRESS, helloOf(PROTOCOL_VERSION, STRANGER_START));
        smallGround.link().inject(STRANGER_ADDRESS + 1,
                                  helloOf(PROTOCOL_VERSION, STRANGER_START + 1));

        for (act::os::Clock::duration elapsed{}; elapsed < 2s; elapsed += ANNOUNCE_PERIOD)
        {
            smallGround.link().inject(
                STRANGER_ADDRESS,
                announcementOf(FIRST_ID, datalink_NodeType_FLIGHT_CONTROLLER));
            smallGround.link().inject(
                STRANGER_ADDRESS + 1,
                announcementOf(SECOND_ID, datalink_NodeType_FLIGHT_CONTROLLER));
            advance(ANNOUNCE_PERIOD);
        }

        EXPECT_EQ(countLines(smallGround.sink.lines, "table full"), 1U);
        EXPECT_EQ(countLines(smallGround.sink.lines,
                             " ERROR datalink: table full: node 00000000000000e2 ignored"),
                  1U);
        EXPECT_TRUE(smallGround.manager.typeOf(FIRST_ID).has_value());
        EXPECT_FALSE(smallGround.manager.typeOf(SECOND_ID).has_value());
        EXPECT_GT(smallGround.manager.counters().node.tableFull, 1U);
        smallGround.manager.stop();
    }

    TEST_F(DatalinkFixture, AWatchMayUseTheManagerInItsMethod)
    {
        const Echo echo{m_ground.manager};
        const NodeRecorder groundSeen{m_ground.manager, NodeType::FLIGHT_CONTROLLER};
        const GroundRecorder<datalink_test_TestGround> records{m_ground.manager};
        const MessageRecorder<datalink_test_TestNoAck> replies{m_drone.manager};
        ReliableSenderBuffers<1, 1> slots;
        OneOfTypeSender<datalink_test_TestGround> sender{m_drone.manager,
                                                         NodeType::BACKEND,
                                                         slots.storage()};
        advance(ANNOUNCE_PERIOD);

        EXPECT_EQ(m_drone.manager.send(TO_GROUND, acked(VALUE)), SendResult::OK);
        EXPECT_EQ(sender.send(ground(VALUE)), ReliableSendResult::OK);
        settle();

        EXPECT_EQ(echo.replies, (std::vector<SendResult>{SendResult::OK}));
        EXPECT_EQ(replies.values, (std::vector<std::uint32_t>{VALUE}));
        EXPECT_EQ(groundSeen.events, (std::vector<std::string>{"appeared d1"}));
        EXPECT_EQ(records.values, (std::vector<std::uint32_t>{VALUE}));
    }

    TEST_F(DatalinkFixture, TheLogsAndTheLinksAreCalledWithTheLockReleased)
    {
        // A ground whose logs and link take its lock, in place of the one of the fixture: a log or
        // a frame sent with the lock held fails the test.
        m_ground.manager.stop();
        LockCheckingSink sink;
        diag::DiagManager diag{m_clocks, sink};
        Thread thread{DatalinkManager::QUEUE_CAPACITY};
        MemoryLink memoryLink{GROUND_ADDRESS};
        LockCheckingLink link{memoryLink};
        DatalinkBuffers<1, NODES, NEIGHBOURS, IN_FLIGHT> buffers;
        const std::array<LinkConfig, 1> links{{{.link = &link, .timing = TIMING}}};
        DatalinkManager lockedGround{
            m_clocks,
            m_time,
            diag,
            thread,
            links,
            {.id = GROUND_ID, .type = NodeType::BACKEND, .start = GROUND_START},
            buffers.storage()};
        sink.manager = &lockedGround;
        link.manager = &lockedGround;
        MemoryLink::Connect(m_drone.link(), memoryLink);
        ASSERT_TRUE(diag.init());
        ASSERT_TRUE(lockedGround.init());
        thread.start(lockedGround);
        settleAlso(thread);
        const MessageRecorder<datalink_test_TestAcked> received{lockedGround};
        const MessageRecorder<datalink_test_TestAcked> duplicate{lockedGround};
        const GroundRecorder<datalink_test_TestGround> records{lockedGround};
        const NodeRecorder groundSeen{lockedGround, NodeType::FLIGHT_CONTROLLER};
        ReliableSenderBuffers<1, 1> slots;
        OneOfTypeSender<datalink_test_TestGround> sender{m_drone.manager,
                                                         NodeType::BACKEND,
                                                         slots.storage()};

        advance(ANNOUNCE_PERIOD);
        EXPECT_EQ(m_drone.manager.send(TO_GROUND, acked(VALUE)), SendResult::OK);
        EXPECT_EQ(sender.send(ground(VALUE)), ReliableSendResult::OK);
        advance(RELIABLE_ACK_PERIOD);
        static_cast<void>(lockedGround.counters());
        m_drone.link().setDown(true);
        advance(LOST_AFTER + TICK_PERIOD);
        lockedGround.stop();

        EXPECT_EQ(received.values, (std::vector<std::uint32_t>{VALUE}));
        EXPECT_EQ(records.values, (std::vector<std::uint32_t>{VALUE}));
        EXPECT_EQ(groundSeen.events, (std::vector<std::string>{"appeared d1", "lost d1"}));
        // The second watch, the node appeared, the node lost.
        EXPECT_EQ(countLines(sink.lines, " datalink: "), 3U);
    }

    TEST_F(DatalinkFixture, EachTurnFlushesEveryLinkAfterItsSends)
    {
        m_ground.manager.stop();
        diag::CaptureLogSink sink;
        diag::DiagManager diag{m_clocks, sink};
        Thread thread{DatalinkManager::QUEUE_CAPACITY};
        MemoryLink memoryLink{GROUND_ADDRESS};
        FlushRecordingLink link{memoryLink};
        DatalinkBuffers<1, NODES, NEIGHBOURS, IN_FLIGHT> buffers;
        const std::array<LinkConfig, 1> links{{{.link = &link, .timing = TIMING}}};
        DatalinkManager recordingGround{
            m_clocks,
            m_time,
            diag,
            thread,
            links,
            {.id = GROUND_ID, .type = NodeType::BACKEND, .start = GROUND_START},
            buffers.storage()};
        MemoryLink::Connect(m_drone.link(), memoryLink);
        ASSERT_TRUE(diag.init());
        ASSERT_TRUE(recordingGround.init());
        thread.start(recordingGround);
        settleAlso(thread);
        advance(ANNOUNCE_PERIOD);
        link.clear();

        // One turn: the message is sent to the drone, then the link is flushed.
        EXPECT_EQ(recordingGround.send(Destination::ToNode(DRONE_ID), acked(VALUE)),
                  SendResult::OK);
        ASSERT_TRUE(thread.runOne());

        const std::vector<std::string> &calls = link.calls();
        ASSERT_FALSE(calls.empty());
        EXPECT_EQ(calls.back(), "flush");
        EXPECT_EQ(std::ranges::count(calls, "flush"), 1);
        EXPECT_EQ(std::ranges::count(calls, "send"), 1);
        recordingGround.stop();
    }

    TEST_F(DatalinkFixture, AFlushIsCalledWithTheLockReleased)
    {
        // As TheLogsAndTheLinksAreCalledWithTheLockReleased: the link takes the lock of its
        // manager at each flush, which fails the test when the manager holds it.
        m_ground.manager.stop();
        diag::CaptureLogSink sink;
        diag::DiagManager diag{m_clocks, sink};
        Thread thread{DatalinkManager::QUEUE_CAPACITY};
        MemoryLink memoryLink{GROUND_ADDRESS};
        LockCheckingLink link{memoryLink};
        DatalinkBuffers<1, NODES, NEIGHBOURS, IN_FLIGHT> buffers;
        const std::array<LinkConfig, 1> links{{{.link = &link, .timing = TIMING}}};
        DatalinkManager lockedGround{
            m_clocks,
            m_time,
            diag,
            thread,
            links,
            {.id = GROUND_ID, .type = NodeType::BACKEND, .start = GROUND_START},
            buffers.storage()};
        link.manager = &lockedGround;
        MemoryLink::Connect(m_drone.link(), memoryLink);
        ASSERT_TRUE(diag.init());
        ASSERT_TRUE(lockedGround.init());
        thread.start(lockedGround);
        settleAlso(thread);

        advance(ANNOUNCE_PERIOD);

        EXPECT_GT(link.flushes(), 0U);
        lockedGround.stop();
    }

    TEST_F(DatalinkFixture, ALinkWithNoThreadGivesItsFramesInTheTurnsOfTheThread)
    {
        // A ground whose link gives its frames only when the thread has it receive, with the lock
        // released: a frame given with the lock held fails the test.
        m_ground.manager.stop();
        diag::CaptureLogSink sink;
        diag::DiagManager diag{m_clocks, sink};
        Thread thread{DatalinkManager::QUEUE_CAPACITY};
        MemoryLink memoryLink{GROUND_ADDRESS};
        PollingLink link{memoryLink};
        DatalinkBuffers<1, NODES, NEIGHBOURS, IN_FLIGHT> buffers;
        const std::array<LinkConfig, 1> links{{{.link = &link, .timing = TIMING}}};
        DatalinkManager pollingGround{
            m_clocks,
            m_time,
            diag,
            thread,
            links,
            {.id = GROUND_ID, .type = NodeType::BACKEND, .start = GROUND_START},
            buffers.storage()};
        link.manager = &pollingGround;
        MemoryLink::Connect(m_drone.link(), memoryLink);
        ASSERT_TRUE(diag.init());
        ASSERT_TRUE(pollingGround.init());
        thread.start(pollingGround);
        settleAlso(thread);
        const MessageRecorder<datalink_test_TestAcked> received{pollingGround};
        const NodeRecorder groundSeen{pollingGround, NodeType::FLIGHT_CONTROLLER};

        advance(ANNOUNCE_PERIOD);
        EXPECT_EQ(m_drone.manager.send(TO_GROUND, acked(VALUE)), SendResult::OK);
        advance(TICK_PERIOD);

        EXPECT_EQ(received.values, (std::vector<std::uint32_t>{VALUE}));
        EXPECT_EQ(groundSeen.events, (std::vector<std::string>{"appeared d1"}));
        EXPECT_GT(link.receives(), 0U);
        EXPECT_EQ(link.waiting(), 0U);
        pollingGround.stop();
    }

    TEST_F(DatalinkFixture, FramesDueAskOneTurnWhichHasEachLinkReceive)
    {
        m_ground.manager.stop();
        diag::CaptureLogSink sink;
        diag::DiagManager diag{m_clocks, sink};
        Thread thread{DatalinkManager::QUEUE_CAPACITY};
        MemoryLink memoryLink{GROUND_ADDRESS};
        PollingLink link{memoryLink};
        DatalinkBuffers<1, NODES, NEIGHBOURS, IN_FLIGHT> buffers;
        const std::array<LinkConfig, 1> links{{{.link = &link, .timing = TIMING}}};
        DatalinkManager pollingGround{
            m_clocks,
            m_time,
            diag,
            thread,
            links,
            {.id = GROUND_ID, .type = NodeType::BACKEND, .start = GROUND_START},
            buffers.storage()};
        ASSERT_TRUE(diag.init());
        ASSERT_TRUE(pollingGround.init());
        thread.start(pollingGround);
        thread.runUntilIdle();
        const std::size_t before = link.receives();

        // Two before the turn, as from two interrupts: one wake-up waits.
        link.signal();
        link.signal();
        EXPECT_EQ(thread.pending(), 1U);
        ASSERT_TRUE(thread.runOne());

        EXPECT_EQ(link.receives(), before + 1);
        EXPECT_EQ(thread.pending(), 0U);
        pollingGround.stop();
    }

    TEST_F(DatalinkFixture, EachLinkIsStartedBeforeItsFirstBroadcast)
    {
        // The first turn, asked by init(), runs once the object starts: its beacons find the
        // links started.
        StartNode node{m_clocks, m_time, AbsLink::StartResult::OK};
        ASSERT_TRUE(node.diag.init());

        ASSERT_TRUE(node.manager.init());
        node.thread.start(node.manager);
        ASSERT_TRUE(node.thread.runOne());

        for (const std::string_view link : {"0", "1"})
        {
            const std::size_t started = placeOf(node.events, std::format("start {}", link));
            const std::size_t broadcast = placeOf(node.events, std::format("broadcast {}", link));
            ASSERT_LT(broadcast, node.events.size()) << "link " << link << " broadcast nothing";
            EXPECT_LT(started, broadcast) << "link " << link << " broadcast before its start";
        }
        EXPECT_EQ(countLines(node.sink.lines, "did not start"), 0U);
    }

    TEST_F(DatalinkFixture, ALinkThatDoesNotStartStopsTheLinksStartedAndAsksNoTurn)
    {
        StartNode node{m_clocks, m_time, AbsLink::StartResult::NO_SOCKET};
        ASSERT_TRUE(node.diag.init());

        EXPECT_FALSE(node.manager.init());

        EXPECT_EQ(node.events, (StartEvents{"start 0", "start 1", "stop 0"}));
        EXPECT_EQ(countLines(node.sink.lines, "link 1 did not start"), 1U);
        // Neither the wake-up of init() nor the tick.
        m_system.advance(2 * TICK_PERIOD);
        EXPECT_EQ(node.thread.pending(), 0U);
    }

    /** @brief What init() did of a node whose links have a window */
    struct WindowOutcome
    {
        bool initialised = false; ///< init() returned true
        std::size_t refusals = 0; ///< The error lines that name the windows
        bool linkStarted = false; ///< A link was started
    };

    /** @brief Makes a node of links of a window, and runs its init() */
    WindowOutcome initWithWindow(time::Clocks clocks, time::TimeManager &time, std::size_t window)
    {
        StartNode node{clocks, time, AbsLink::StartResult::OK, window};
        EXPECT_TRUE(node.diag.init());
        WindowOutcome outcome;
        outcome.initialised = node.manager.init();
        outcome.refusals = countLines(node.sink.lines, "a window of 1 to");
        outcome.linkStarted = !node.events.empty();
        return outcome;
    }

    TEST_F(DatalinkFixture, ALinkWithAWindowOutOfRangeIsRefused)
    {
        for (const std::size_t window : {std::size_t{0}, MAX_WINDOW + 1})
        {
            const WindowOutcome refused = initWithWindow(m_clocks, m_time, window);

            EXPECT_FALSE(refused.initialised) << "window " << window;
            EXPECT_EQ(refused.refusals, 1U) << "window " << window;
            EXPECT_FALSE(refused.linkStarted) << "window " << window;
        }

        EXPECT_TRUE(initWithWindow(m_clocks, m_time, MAX_WINDOW).initialised);
    }

} // namespace
} // namespace quadrille::datalink
