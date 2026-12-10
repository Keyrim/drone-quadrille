#pragma once

#include "speed_math.hpp"

#include "datalink/constants/datalink_constants.hpp"
#include "datalink/constants/link_timings.hpp"
#include "datalink/models/datalink_buffers.hpp"
#include "datalink/models/datalink_counters.hpp"
#include "datalink/models/link_config.hpp"
#include "datalink/models/link_layer_counters.hpp"
#include "datalink/models/node_identity.hpp"
#include "datalink/models/node_layer_counters.hpp"
#include "datalink/models/reliable_counters.hpp"
#include "datalink/models/reliable_receiver_buffers.hpp"
#include "datalink/models/reliable_sender_buffers.hpp"
#include "datalink/models/transport_counters.hpp"
#include "datalink/services/abs_datalink_driver.hpp"
#include "datalink/services/abs_link.hpp"
#include "datalink/services/datalink_manager.hpp"
#include "datalink/services/node_watch.hpp"
#include "datalink/services/one_of_type_sender.hpp"
#include "datalink/services/reliable_receiver.hpp"
#include "datalink/services/reliable_sender_base.hpp"
#include "datalink/types/node_id.hpp"
#include "datalink/types/node_id_text.hpp"
#include "datalink/types/node_type.hpp"
#include "datalink/types/take_result.hpp"
#include "diag/services/diag_manager.hpp"
#include "diag/services/logger.hpp"
#include "test_messages.pb.h"
#include "time/services/time_manager.hpp"
#include "time/types/clocks.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <bitset>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <optional>

namespace quadrille::datalink
{

/** @brief How a LinkSpeedTest runs: given by the program of its board */
struct LinkSpeedTestOptions
{
    NodeIdentity self;  ///< What this node is: its identity, its type and its start number
    NodeType peer;      ///< The type of the node at the other end of the link
    bool sends;         ///< This node sends its records (speedTestSends() of its type)
    bool peerSends;     ///< The peer sends its records: one that never comes is lost
    std::uint32_t baud; ///< The baud rate of the link, for the theoretical throughput
    /** @brief The longest wait for the peer, in milliseconds; 0 waits for ever */
    std::uint32_t peerWaitMs;
};

/** @brief What a LinkSpeedTest measured, and whether it passed */
struct LinkSpeedTestResult
{
    bool peerMet; ///< The peer appeared within peerWaitMs
    /** @brief Nothing lost and nothing taken twice: the peer met, every record of this node taken
     *         and acknowledged when it sends, RECORDS records taken once when its peer sends, none
     *         taken again, no number out of the run */
    bool passed;
    std::uint32_t taken; ///< The records the sender took, out of RECORDS
    std::uint32_t
        refusedFull;        ///< The sends refused, the stream full, each tried again after a sleep
    std::uint32_t received; ///< The records of the peer taken once: numbers new to the bitmap
    std::uint32_t duplicates; ///< The records of the peer taken again: numbers marked already
    /** @brief From the first send to the last record acknowledged, in milliseconds, to the period
     *         of the polls; to the end of the run when some are not; 0 when this node sends none */
    std::uint32_t sendMs;
    /** @brief From the first record of the peer taken once to the last, in milliseconds */
    std::uint32_t receiveMs;
};

/**
 * @brief The speed test of a link: one node of datalink over the link given, under the time and
 *        the diag given, which sends its records to its peer as fast as the reliable delivery
 *        takes them, takes those of its peer, and logs what it measured
 *
 * run():
 * 1. starts a manager over the link, timed by UART_TIMING, and waits for a node of the type of the
 *    peer, logging a line every WAIT_LINE_MS; past peerWaitMs, unless it is 0, it reports no peer;
 * 2. once the peer appeared, a node that sends sends RECORDS TestSpeed, full
 * (speed::fullMessage()), through a OneOfTypeSender to the type of the peer: a send refused, the
 * stream full, is tried again after a sleep of RETRY_MS, and counted;
 * 3. meanwhile, each record of the peer, taken through a ReliableReceiver, marks its number in a
 *    bitmap of RECORDS; a number marked already is taken again, one past the run a defect;
 * 4. it ends when its own records are all acknowledged (ReliableSenderBase::held() at 0), or it
 *    sends none, and it took RECORDS records, or its peer sends none, or nothing new came for
 *    IDLE_END_MS; RUN_BOUND_MS after the peer appeared, it ends in any case;
 * 5. it logs its report through the logger `speed-test`, one fact per line, in integers: the
 *    settings, what it sent, what it received, the theoretical throughput and how it is made, the
 *    counters of the manager for its link, of the sender and of the receiver; then a last line,
 *    `speed test: done` or `speed test: no peer`.
 *
 * A throughput counts RELIABLE_PAYLOAD_SIZE bytes per record, as the theoretical throughput does
 * (speed::theoretical()). The theoretical throughput takes the frame of a record of this node
 * (speed::recordFrameBytes()): the start number of the peer, which sizes the frames of its
 * records, is not known here.
 *
 * @note No GoogleTest and no allocation: the programs of the boards run it, as the unit test does
 *       on the laptop. run() is called once, and returns with the manager still running: the peer
 *       may wait for the acknowledgement of its last records. stop(), or the destructor, stops it;
 *       on a board, a static of the program, never destroyed.
 */
class LinkSpeedTest
{
  public:
    /** @brief The records a node that sends sends */
    static constexpr std::uint32_t RECORDS = speed::RECORDS;
    /** @brief The records the sender holds until acknowledged: as many as go at once */
    static constexpr std::size_t SLOTS = RELIABLE_WINDOW;
    /** @brief Nothing new from a peer that sends for this long, in milliseconds, ends the wait
     *         for its records: those not taken are missing */
    static constexpr std::uint32_t IDLE_END_MS = 5000;
    /** @brief The longest run once the peer appeared, in milliseconds */
    static constexpr std::uint32_t RUN_BOUND_MS = 120'000;
    /** @brief The period of the line logged while the peer does not appear, in milliseconds */
    static constexpr std::uint32_t WAIT_LINE_MS = 2000;

  public:
    /**
     * @brief Constructor; nothing runs until run()
     * @param time The time, started before run(); must outlive the test
     * @param diag The logs, started before run(); must outlive the test
     * @param driver The driver of datalink of the node; must outlive the test
     * @param link The link to the peer, at the baud rate of options.baud; must outlive the test
     * @param options How the test runs
     */
    LinkSpeedTest(time::TimeManager &time,
                  diag::DiagManager &diag,
                  AbsDatalinkDriver &driver,
                  AbsLink &link,
                  LinkSpeedTestOptions options)
        : m_time(time),
          m_options(options),
          m_logger(diag.createLogger("speed-test")),
          m_links{{{.link = &link, .timing = UART_TIMING}}},
          m_manager(time, diag, driver, m_links, options.self, m_buffers.storage())
    {
    }

    /** @brief Stop the manager, then the watches and the sender go */
    ~LinkSpeedTest()
    {
        stop();
    }

    LinkSpeedTest(const LinkSpeedTest &) = delete;
    LinkSpeedTest(LinkSpeedTest &&) = delete;
    LinkSpeedTest &operator=(const LinkSpeedTest &) = delete;
    LinkSpeedTest &operator=(LinkSpeedTest &&) = delete;

  public:
    /**
     * @brief Run the test, then log its report; called once
     * @param sleep Blocks the calling task until a later tick of the scheduler, about the time
     *              asked, and for at least one tick for any time not zero, so that the tasks of
     *              lower priority run (datalink, the receive of the link). A refused send is tried
     *              again after the sleep RETRY_MS asks: the tick decides how long it lasts, 10 ms
     *              on the ESP32-C3 whose tick is 100 Hz, so a longer sleep means more refusedFull
     *              but the same run
     * @return What it measured, and whether it passed; all false and zero when datalink did not
     *         start, the reason logged
     */
    [[nodiscard]] LinkSpeedTestResult run(void (*sleep)(std::uint32_t milliseconds))
    {
        m_sleep = sleep;
        LinkSpeedTestResult result{};
        // Before the thread of datalink starts, which reads it.
        m_origin = m_time.now<time::SystemClock>();
        if (!m_manager.init())
        {
            m_logger.error() << "speed test: datalink did not start";
            return result;
        }
        Watches &watches = m_watches.emplace(*this);

        result.peerMet = waitForPeer();
        if (!result.peerMet)
        {
            report(watches, result, watches.sender.held(), m_outOfRange.load());
            m_logger.info() << "speed test: no peer";
            return result;
        }
        // The first record goes at once.
        const std::uint32_t metMs = elapsedMs();
        const std::uint32_t endMs = metMs + RUN_BOUND_MS;
        if (m_options.sends)
        {
            sendRecords(watches.sender, result, endMs);
        }
        waitForTheEnd(watches.sender, result, metMs, endMs);

        const std::uint32_t held = watches.sender.held();
        result.received = m_received.load();
        result.duplicates = m_duplicates.load();
        const std::uint32_t outOfRange = m_outOfRange.load();
        result.receiveMs =
            result.received > 0 ? m_lastReceivedMs.load() - m_firstReceivedMs.load() : 0;
        result.passed = (!m_options.sends || (result.taken == RECORDS && held == 0)) &&
                        (!m_options.peerSends || result.received == RECORDS) &&
                        result.duplicates == 0 && outOfRange == 0;
        report(watches, result, held, outOfRange);
        m_logger.info() << "speed test: done";
        return result;
    }

    /** @brief Stop the manager; the watches may then go. Nothing when not started */
    void stop()
    {
        m_manager.stop();
    }

  private:
    /** @brief The watch, the receiver and the sender, made once the manager is started */
    struct Watches
    {
        /** @brief Make them, for the methods of the test */
        explicit Watches(LinkSpeedTest &test)
            : peer(test.m_manager
                       .watchNodes<&LinkSpeedTest::onPeerAppeared, &LinkSpeedTest::onPeerLost>(
                           test, test.m_options.peer)),
              receiver(
                  test.m_manager.receiveReliable<datalink_test_TestSpeed, &LinkSpeedTest::onRecord>(
                      test, test.m_streams.streams())),
              sender(test.m_manager, test.m_options.peer, test.m_slots.storage())
        {
        }

        NodeWatch peer;                                  ///< Tells when the peer appears
        ReliableReceiver receiver;                       ///< Takes the records of the peer
        OneOfTypeSender<datalink_test_TestSpeed> sender; ///< Sends the records to the peer
    };

    /** @brief The nodes of the table: the peer, and one more for a peer that restarts with a new
     *         identity before the old one is lost */
    static constexpr std::size_t NODES = 2;
    static constexpr std::size_t NEIGHBOURS = 1; ///< The link has one other end
    /** @brief The DATA in flight on the link layer: the window of its one neighbour */
    static constexpr std::size_t IN_FLIGHT = NEIGHBOURS * MAX_IN_FLIGHT_PER_NEIGHBOUR;
    /** @brief The blocks queued for the thread: a window of DATA of the peer, and the ACK of a
     *         window of its own */
    static constexpr std::size_t RECEIVED = 2 * MAX_IN_FLIGHT_PER_NEIGHBOUR;
    static constexpr std::size_t SENDERS = 1;    ///< The streams received: those of the peer
    static constexpr std::uint32_t RETRY_MS = 1; ///< The wait before a refused send again
    static constexpr std::uint32_t POLL_MS = 10; ///< The period of the waits for a condition
    /** @brief The pause after each line of the report: a sink that drops the lines it cannot hold,
     *         as RTT on the flight controller board, keeps each */
    static constexpr std::uint32_t LINE_PAUSE_MS = 10;

    /**
     * @brief Wait for the peer, logging a line every WAIT_LINE_MS
     * @return True once it appeared, false past peerWaitMs, unless it is 0
     */
    [[nodiscard]] bool waitForPeer() const
    {
        std::uint32_t nextLineMs = WAIT_LINE_MS;
        while (!m_peerMet.load())
        {
            const std::uint32_t waitedMs = elapsedMs();
            if (m_options.peerWaitMs != 0 && waitedMs >= m_options.peerWaitMs)
            {
                return false;
            }
            if (waitedMs >= nextLineMs)
            {
                m_logger.info() << "speed test: waiting for the " << nodeTypeName(m_options.peer)
                                << ", ms " << waitedMs;
                nextLineMs += WAIT_LINE_MS;
            }
            m_sleep(POLL_MS);
        }
        return true;
    }

    /**
     * @brief Send the RECORDS records, each tried again after a sleep of RETRY_MS while the stream
     * is full, until the bound of the run
     * @param sender The sender of the records
     * @param result Where taken and refusedFull are counted
     * @param endMs The bound of the run, from the start of run()
     */
    void sendRecords(OneOfTypeSender<datalink_test_TestSpeed> &sender,
                     LinkSpeedTestResult &result,
                     std::uint32_t endMs) const
    {
        for (std::uint32_t number = 0; number < RECORDS; ++number)
        {
            const datalink_test_TestSpeed message = speed::fullMessage(number);
            ReliableSendResult sent = sender.send(message);
            while (sent == ReliableSendResult::FULL)
            {
                ++result.refusedFull;
                if (elapsedMs() >= endMs)
                {
                    return; // the records not taken show in the report
                }
                m_sleep(RETRY_MS);
                sent = sender.send(message);
            }
            if (sent != ReliableSendResult::OK)
            {
                m_logger.error() << "speed test: record " << number
                                 << " refused: " << static_cast<unsigned>(sent);
                return;
            }
            ++result.taken;
        }
    }

    /**
     * @brief Wait until the records of this node are acknowledged and those of the peer taken, as
     *        run() says, or the bound of the run
     * @param sender The sender of the records
     * @param result Where sendMs is written
     * @param metMs When the peer appeared and the first record went, from the start of run()
     * @param endMs The bound of the run, from the start of run()
     */
    void waitForTheEnd(const OneOfTypeSender<datalink_test_TestSpeed> &sender,
                       LinkSpeedTestResult &result,
                       std::uint32_t metMs,
                       std::uint32_t endMs) const
    {
        bool acknowledged = !m_options.sends;
        while (true)
        {
            if (!acknowledged && result.taken == RECORDS && sender.held() == 0)
            {
                acknowledged = true;
                result.sendMs = elapsedMs() - metMs;
            }
            const std::uint32_t received = m_received.load();
            const std::uint32_t lastNewMs = received > 0 ? m_lastReceivedMs.load() : metMs;
            // Read after lastNewMs: never before it.
            const std::uint32_t nowMs = elapsedMs();
            const bool receiveOver =
                !m_options.peerSends || received >= RECORDS || nowMs >= lastNewMs + IDLE_END_MS;
            if ((acknowledged && receiveOver) || nowMs >= endMs)
            {
                if (!acknowledged)
                {
                    result.sendMs = nowMs - metMs;
                }
                return;
            }
            m_sleep(POLL_MS);
        }
    }

    /**
     * @brief Log the report, one fact per line, in integers
     * @param watches The sender and the receiver
     * @param result What the run measured
     * @param held The records the sender still holds
     * @param outOfRange The records of the peer numbered past the run
     */
    void report(const Watches &watches,
                const LinkSpeedTestResult &result,
                std::uint32_t held,
                std::uint32_t outOfRange) const
    {
        line("settings: baud ", m_options.baud);
        line("settings: sends ", m_options.sends);
        line("settings: peer sends ", m_options.peerSends);
        line("settings: records ", RECORDS);

        const std::uint32_t sentRate =
            speed::bytesPerSecond(std::uint64_t{result.taken} * RELIABLE_PAYLOAD_SIZE,
                                  result.sendMs);
        line("sent: records taken ", result.taken);
        line("sent: sends refused full, tried again ", result.refusedFull);
        line("sent: records not acknowledged ", held);
        line("sent: ms from the first send to the last acknowledgement ", result.sendMs);
        line("sent: bytes per second ", sentRate);

        // The identity of the peer only sizes a fixed64: any value does before it appeared.
        const NodeId peer = result.peerMet ? m_peerId : NodeId{0};
        const std::size_t frameBytes =
            speed::recordFrameBytes(m_options.self.id, m_options.self.start, peer);
        const std::uint32_t theoretical = speed::theoretical(m_options.baud, frameBytes);
        const std::uint32_t receivedRate =
            speed::bytesPerSecond(std::uint64_t{result.received} * RELIABLE_PAYLOAD_SIZE,
                                  result.receiveMs);
        line("received: records taken once ", result.received);
        line("received: records taken again ", result.duplicates);
        line("received: records numbered past the run ", outOfRange);
        if (m_options.peerSends)
        {
            line("received: records missing ", RECORDS - std::min(result.received, RECORDS));
        }
        line("received: ms from the first record to the last ", result.receiveMs);
        line("received: bytes per second ", receivedRate);
        line("received: share of the theoretical, in tenths of a percent ",
             speed::shareTenths(receivedRate, theoretical));

        line("theoretical: bytes of the frame of a record ", frameBytes);
        line("theoretical: bytes per second, baud / ",
             speed::BITS_PER_BYTE,
             " x ",
             RELIABLE_PAYLOAD_SIZE,
             " / bytes of a frame: ",
             theoretical);
        if (m_options.sends && m_options.peerSends)
        {
            line("theoretical: both ways at once, each ACK waits behind the frames of the other "
                 "way: the window of the link, ",
                 MAX_IN_FLIGHT_PER_NEIGHBOUR,
                 " frames, bounds each way below the theoretical");
        }

        const DatalinkCounters counters = m_manager.counters();
        const TransportCounters &transport = counters.transport.at(0);
        line("transport: droppedCobs ", transport.droppedCobs);
        line("transport: droppedCrc ", transport.droppedCrc);
        line("transport: droppedOversize ", transport.droppedOversize);
        line("transport: lostBytes ", transport.lostBytes);
        line("transport: lineErrors ", transport.lineErrors);
        line("manager: receivedQueueFull ", counters.receivedQueueFull.at(0));
        const LinkLayerCounters &link = counters.link.at(0);
        line("link layer: failedAfterRetries ", link.failedAfterRetries);
        line("link layer: refusedWindowFull ", link.refusedWindowFull);
        line("link layer: refusedNack ", link.refusedNack);
        line("link layer: duplicates ", link.duplicates);
        line("link layer: incompatible ", link.incompatible);
        line("link layer: malformed ", link.malformed);
        line("link layer: neighboursFull ", link.neighboursFull);
        line("link layer: secondAddress ", link.secondAddress);
        const NodeLayerCounters &node = counters.node;
        line("node layer: noRoute ", node.noRoute);
        line("node layer: unknownSource ", node.unknownSource);
        line("node layer: malformed ", node.malformed);
        line("node layer: noNodeOfType ", node.noNodeOfType);
        line("node layer: linkRefused ", node.linkRefused);
        line("node layer: tableFull ", node.tableFull);
        line("manager: notTaken ", counters.notTaken);
        const ReliableCounters sender = watches.sender.counters();
        line("sender: refusedFull ", sender.refusedFull);
        line("sender: droppedForgotten ", sender.droppedForgotten);
        line("sender: refusedUnknownNode ", sender.refusedUnknownNode);
        line("sender: refusedNoStream ", sender.refusedNoStream);
        const ReliableCounters receiver = watches.receiver.counters();
        line("receiver: droppedTooFar ", receiver.droppedTooFar);
        line("receiver: receiversFull ", receiver.receiversFull);
    }

    /**
     * @brief Log a line of the report, then pause LINE_PAUSE_MS
     * @param parts What the line holds, each written as the log writes it
     */
    template <class... TParts>
    void line(const TParts &...parts) const
    {
        {
            auto log = m_logger.info();
            (log << ... << parts);
        }
        m_sleep(LINE_PAUSE_MS);
    }

    /**
     * @brief Get the time since the start of run()
     * @return The milliseconds, on the system clock
     */
    [[nodiscard]] std::uint32_t elapsedMs() const
    {
        return static_cast<std::uint32_t>(std::chrono::duration_cast<std::chrono::milliseconds>(
                                              m_time.now<time::SystemClock>() - m_origin)
                                              .count());
    }

    /** @brief A node of the type of the peer appears: the first is the peer; in the thread of
     *         datalink */
    void onPeerAppeared(NodeId node)
    {
        if (!m_peerMet.load())
        {
            m_peerId = node;
            m_peerMet.store(true);
            m_logger.info() << "speed test: peer met: " << NodeIdText{node}.text();
            return;
        }
        m_logger.warning() << "speed test: peer appeared again or another one: "
                           << NodeIdText{node}.text() << ", the peer met is "
                           << NodeIdText{m_peerId}.text();
    }

    /** @brief The peer is lost: its records and the acknowledgements of those of this node wait;
     *         in the thread of datalink */
    void onPeerLost(NodeId node)
    {
        m_logger.warning() << "speed test: peer lost: " << NodeIdText{node}.text();
    }

    /** @brief Take a record of the peer: mark its number; in the thread of datalink */
    TakeResult onRecord(NodeId /*source*/, const datalink_test_TestSpeed &message)
    {
        if (message.number >= RECORDS)
        {
            m_outOfRange.fetch_add(1U);
            return TakeResult::OK;
        }
        if (m_seen[message.number])
        {
            m_duplicates.fetch_add(1U);
            return TakeResult::OK;
        }
        m_seen[message.number] = true;
        const std::uint32_t nowMs = elapsedMs();
        if (m_received.load() == 0)
        {
            m_firstReceivedMs.store(nowMs);
        }
        m_lastReceivedMs.store(nowMs);
        m_received.fetch_add(1U);
        return TakeResult::OK;
    }

    time::TimeManager &m_time;
    const LinkSpeedTestOptions m_options;
    diag::Logger m_logger;
    std::array<LinkConfig, 1> m_links;
    DatalinkBuffers<1, NODES, NEIGHBOURS, IN_FLIGHT, RECEIVED> m_buffers;
    DatalinkManager m_manager;
    ReliableSenderBuffers<1, SLOTS> m_slots;    ///< The records the sender holds
    ReliableReceiverBuffers<SENDERS> m_streams; ///< The stream of the receiver
    /** @brief Given to run(), used by its thread only */
    void (*m_sleep)(std::uint32_t milliseconds){nullptr};
    /** @brief The start of run(): written before the thread of datalink starts, read by both */
    time::TimePoint<time::SystemClock> m_origin;
    std::bitset<RECORDS> m_seen;        ///< Used by the thread of datalink only
    std::atomic<bool> m_peerMet{false}; ///< Written by the thread of datalink
    /** @brief Written by the thread of datalink once, before m_peerMet; read once it is true */
    NodeId m_peerId{0};
    std::atomic<std::uint32_t> m_received{0};   ///< Written by the thread of datalink
    std::atomic<std::uint32_t> m_duplicates{0}; ///< Written by the thread of datalink
    std::atomic<std::uint32_t> m_outOfRange{0}; ///< Written by the thread of datalink
    /** @brief Written by the thread of datalink, before m_received leaves 0 */
    std::atomic<std::uint32_t> m_firstReceivedMs{0};
    std::atomic<std::uint32_t> m_lastReceivedMs{0}; ///< Written by the thread of datalink
    /** @brief Last: gone first, once the manager is stopped */
    std::optional<Watches> m_watches;
};

} // namespace quadrille::datalink
