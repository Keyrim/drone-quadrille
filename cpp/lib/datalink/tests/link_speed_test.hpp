#pragma once

#include "speed_math.hpp"
#include "speed_report.hpp"
#include "speed_test_settings.hpp"

#include "datalink/constants/datalink_constants.hpp"
#include "datalink/models/datalink_buffers.hpp"
#include "datalink/models/datalink_counters.hpp"
#include "datalink/models/link_config.hpp"
#include "datalink/models/link_timing.hpp"
#include "datalink/models/node_identity.hpp"
#include "datalink/models/reliable_counters.hpp"
#include "datalink/models/reliable_receiver_buffers.hpp"
#include "datalink/models/reliable_sender_buffers.hpp"
#include "datalink/services/abs_link.hpp"
#include "datalink/services/datalink_manager.hpp"
#include "datalink/services/node_watch.hpp"
#include "datalink/services/one_of_type_sender.hpp"
#include "datalink/services/reliable_receiver.hpp"
#include "datalink/services/reliable_sender_base.hpp"
#include "datalink/types/datalink_wake_up.hpp"
#include "datalink/types/node_id.hpp"
#include "datalink/types/node_id_text.hpp"
#include "datalink/types/node_type.hpp"
#include "datalink/types/take_result.hpp"
#include "diag/services/diag_manager.hpp"
#include "diag/services/logger.hpp"
#include "test_messages.pb.h"
#include "time/services/time_manager.hpp"
#include "time/types/clocks.hpp"

#include <act_ao/abs_active_object.hpp>
#include <act_os/clock.hpp>
#include <act_timer/abs_timer_manager.hpp>

#include <algorithm>
#include <array>
#include <atomic>
#include <bitset>
#include <cassert>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <optional>

namespace quadrille::datalink
{

/** @brief How a LinkSpeedTest runs: given by the program of its node */
struct LinkSpeedTestOptions
{
    NodeIdentity self;  ///< What this node is: its identity, its type and its start number
    NodeType peer;      ///< The type of the node at the other end of the path
    bool sends;         ///< This node sends its records (speedTestSends() of its type)
    bool peerSends;     ///< The peer sends its records: one that never comes is lost
    SpeedTestPath path; ///< The path of the run, written in the report
    LinkTiming timing;  ///< The times of the link layer of the link: UART_TIMING or UDP_TIMING
    /** @brief The baud rate of the UART on the path, the narrowest hop, for the theoretical
     *         throughput; 0 when no UART is on the path: no theoretical throughput, no share */
    std::uint32_t baud;
    /** @brief The longest wait for the peer, in milliseconds; 0 waits for ever */
    std::uint32_t peerWaitMs;
    /** @brief The most DATA in flight to the peer, 1 to the largest window the test holds (the
     *         template parameter of BasicLinkSpeedTest); the peer takes the same */
    std::size_t window{MAX_IN_FLIGHT_PER_NEIGHBOUR};
    /** @brief The most bytes of a datagram of the link, written in the report; 0 when the link is
     *         not made of datagrams */
    std::size_t datagramSize{0};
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
 * @brief The speed test of a path: one node of datalink at an end of it, over the link given,
 *        under the clocks, the time and the diag given, which sends its records to its peer, at the
 *        other end,
 *        near or behind a relay (LinkRelayNode), as fast as the reliable delivery takes them,
 *        takes those of its peer, and logs what it measured
 *
 * start() starts a manager over the link, timed by options.timing; the program then starts its
 * object. run():
 * 1. waits for a node of the type of the peer, logging a line every WAIT_LINE_MS; past peerWaitMs,
 *    unless it is 0, it reports no peer;
 * 2. once the peer appeared, a node that sends sends RECORDS TestSpeed, full
 * (speed::fullMessage()), through a OneOfTypeSender to the type of the peer: a send refused, the
 * stream full, is tried again after a sleep of RETRY_MS, and counted;
 * 3. meanwhile, each record of the peer, taken through a ReliableReceiver, marks its number in a
 *    bitmap of RECORDS; a number marked already is taken again, one past the run a defect;
 * 4. it ends when its own records are all acknowledged (ReliableSenderBase::held() at 0), or it
 *    sends none, and it took RECORDS records, or its peer sends none, or nothing new came for
 *    IDLE_END_MS; RUN_BOUND_MS after the peer appeared, it ends in any case;
 * 5. it logs its report through the logger `speed-test`, one fact per line, in integers: the
 *    settings, the path among them, what it sent, what it received, the theoretical throughput of
 *    the UART on the path and how it is made, or that there is none, the counters of the manager
 *    for its link (speed_report.hpp), of the sender and of the receiver; then a last line,
 *    `speed test: done` or `speed test: no peer`.
 *
 * A throughput counts RELIABLE_PAYLOAD_SIZE bytes per record, as the theoretical throughput does
 * (speed::theoretical()). The theoretical throughput takes the encoded frame of a record of this
 * node (speed::recordFrameBytes()): the start number of the peer, which sizes the encoded frames of
 * its records, is not known here.
 *
 * @tparam LARGEST_WINDOW The largest window the test holds, options.window at the most: it sizes
 *         the buffers of the link layer. The default holds SPEED_TEST_UDP_WINDOW and the window of
 *         the UART links, for the RAM of the boards; up to MAX_WINDOW for a test of any window.
 *
 * @note No GoogleTest and no allocation: the programs of the boards run it, as the unit test does
 *       on the laptop. start() and run() are called once, and run() returns with the manager still
 *       running: the peer may wait for the acknowledgement of its last records. stop(), then the
 *       stop of the object, stops it; on a board, a static of the program, never destroyed.
 */
template <std::size_t LARGEST_WINDOW = std::max(SPEED_TEST_UDP_WINDOW, MAX_IN_FLIGHT_PER_NEIGHBOUR)>
class BasicLinkSpeedTest
{
    static_assert(LARGEST_WINDOW >= 1 && LARGEST_WINDOW <= MAX_WINDOW,
                  "a window is 1 to MAX_WINDOW");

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
     * @brief Constructor; nothing runs until start()
     * @param clocks The clocks of datalink, started before start(); each must outlive the test
     * @param time The display offset of the node, for datalink, started before start(); must
     *             outlive the test
     * @param diag The logs, started before start(); must outlive the test
     * @param thread The thread of datalink of the node, started by the program once start()
     *               succeeded; must outlive the test
     * @param link The link towards the peer, a UART at options.baud or a link with none; must
     *             outlive the test
     * @param options How the test runs; its window is 1 to LARGEST_WINDOW
     */
    BasicLinkSpeedTest(time::Clocks clocks,
                       time::TimeManager &time,
                       diag::DiagManager &diag,
                       act::ao::AbsActiveObject<DatalinkWakeUp> &thread,
                       AbsLink &link,
                       LinkSpeedTestOptions options)
        : m_system(clocks.system),
          m_options(options),
          m_logger(diag.createLogger("speed-test")),
          m_links{{{.link = &link, .timing = options.timing, .window = options.window}}},
          m_manager(clocks, time, diag, thread, m_links, options.self, m_buffers.storage())
    {
        assert(options.window >= 1 && options.window <= LARGEST_WINDOW);
    }

    /** @brief Stop the manager, then the watches and the sender go; the object is stopped
     *         before */
    ~BasicLinkSpeedTest()
    {
        stop();
    }

    BasicLinkSpeedTest(const BasicLinkSpeedTest &) = delete;
    BasicLinkSpeedTest(BasicLinkSpeedTest &&) = delete;
    BasicLinkSpeedTest &operator=(const BasicLinkSpeedTest &) = delete;
    BasicLinkSpeedTest &operator=(BasicLinkSpeedTest &&) = delete;

  public:
    /**
     * @brief Start the manager; called once, before the object starts
     * @return True when it started; else the reason is logged
     */
    [[nodiscard]] bool start()
    {
        // Before the thread of datalink starts, which reads it.
        m_origin = m_system.now();
        m_started = m_manager.init();
        if (!m_started)
        {
            m_logger.error() << "speed test: datalink did not start";
        }
        return m_started;
    }

    /** @return The manager, the handler of the object */
    [[nodiscard]] DatalinkManager &manager()
    {
        return m_manager;
    }

    /**
     * @brief Run the test, then log its report; called once, once the object is started
     * @param sleep Blocks the calling task until a later tick of the scheduler, about the time
     *              asked, and for at least one tick for any time not zero, so that the tasks of
     *              lower priority run (datalink, the receive of the link). A refused send is tried
     *              again after the sleep RETRY_MS asks: the tick decides how long it lasts, 1 ms
     *              on both boards, whose tick is 1000 Hz; a longer sleep means more refusedFull
     *              but the same run
     * @return What it measured, and whether it passed; all false and zero when datalink did not
     *         start
     */
    [[nodiscard]] LinkSpeedTestResult run(void (*sleep)(std::uint32_t milliseconds))
    {
        m_sleep = sleep;
        LinkSpeedTestResult result{};
        if (!m_started)
        {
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

    /** @brief Stop the manager; once the object is stopped, the watches may go. Nothing when not
     *         started */
    void stop()
    {
        m_manager.stop();
    }

  private:
    /** @brief The watch, the receiver and the sender, made once the manager is started */
    struct Watches
    {
        /** @brief Make them, for the methods of the test */
        explicit Watches(BasicLinkSpeedTest &test)
            : peer(test.m_manager.watchNodes<&BasicLinkSpeedTest::onPeerAppeared,
                                             &BasicLinkSpeedTest::onPeerLost>(test,
                                                                              test.m_options.peer)),
              receiver(test.m_manager
                           .receiveReliable<datalink_test_TestSpeed, &BasicLinkSpeedTest::onRecord>(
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
    static constexpr std::size_t IN_FLIGHT = NEIGHBOURS * LARGEST_WINDOW;
    /** @brief The frames queued for the thread: a window of DATA of the peer, and the ACK of a
     *         window of its own */
    static constexpr std::size_t RECEIVED = 2 * LARGEST_WINDOW;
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
     * @param endMs The bound of the run, from start()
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
     * @param metMs When the peer appeared and the first record went, from start()
     * @param endMs The bound of the run, from start()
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
        line("settings: path ", speedTestPathName(m_options.path));
        if (m_options.baud == 0)
        {
            line("settings: baud none, no UART on the path");
        }
        else
        {
            line("settings: baud ", m_options.baud);
        }
        line("settings: sends ", m_options.sends);
        line("settings: peer sends ", m_options.peerSends);
        line("settings: records ", RECORDS);
        line("settings: window ", m_options.window);
        if (m_options.datagramSize == 0)
        {
            line("settings: datagram size none, the link is not made of datagrams");
        }
        else
        {
            line("settings: datagram size ", m_options.datagramSize);
        }

        const std::uint32_t sentRate =
            speed::bytesPerSecond(std::uint64_t{result.taken} * RELIABLE_PAYLOAD_SIZE,
                                  result.sendMs);
        line("sent: records taken ", result.taken);
        line("sent: sends refused full, tried again ", result.refusedFull);
        line("sent: records not acknowledged ", held);
        line("sent: ms from the first send to the last acknowledgement ", result.sendMs);
        line("sent: bytes per second ", sentRate);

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
        reportTheoretical(result, receivedRate);

        const auto counterLine = [this](const auto &...parts) { this->line(parts...); };
        const DatalinkCounters counters = m_manager.counters();
        speed::reportLinkCounters(counters, 0, "", counterLine);
        speed::reportNodeCounters(counters, counterLine);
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
     * @brief Log the theoretical throughput of the UART on the path, how it is made, and the share
     *        of it received; that there is none when no UART is on the path
     * @param result What the run measured
     * @param receivedRate The bytes per second received
     */
    void reportTheoretical(const LinkSpeedTestResult &result, std::uint32_t receivedRate) const
    {
        if (m_options.baud == 0)
        {
            line("theoretical: none, no UART on the path: the Wi-Fi has no rate to compare to");
            return;
        }
        // The identity of the peer only sizes a fixed64: any value does before it appeared.
        const NodeId peer = result.peerMet ? m_peerId : NodeId{0};
        const std::size_t frameBytes =
            speed::recordFrameBytes(m_options.self.id, m_options.self.start, peer);
        const std::uint32_t theoretical = speed::theoretical(m_options.baud, frameBytes);
        line("received: share of the theoretical, in tenths of a percent ",
             speed::shareTenths(receivedRate, theoretical));
        line("theoretical: bytes of the encoded frame of a record ", frameBytes);
        line("theoretical: bytes per second, baud / ",
             speed::BITS_PER_BYTE,
             " x ",
             RELIABLE_PAYLOAD_SIZE,
             " / bytes of an encoded frame: ",
             theoretical);
        if (m_options.sends && m_options.peerSends)
        {
            line("theoretical: both ways at once, each ACK waits behind the encoded frames of the "
                 "other "
                 "way: the window of the link, ",
                 m_options.window,
                 " frames, bounds each way below the theoretical");
        }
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
     * @brief Get the time since start()
     * @return The milliseconds, on the system clock
     */
    [[nodiscard]] std::uint32_t elapsedMs() const
    {
        return static_cast<std::uint32_t>(
            std::chrono::duration_cast<std::chrono::milliseconds>(m_system.now() - m_origin)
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

    act::timer::AbsTimerManager &m_system; ///< The system clock
    const LinkSpeedTestOptions m_options;
    diag::Logger m_logger;
    std::array<LinkConfig, 1> m_links;
    DatalinkBuffers<1, NODES, NEIGHBOURS, IN_FLIGHT, RECEIVED> m_buffers;
    DatalinkManager m_manager;
    ReliableSenderBuffers<1, SLOTS> m_slots;    ///< The records the sender holds
    ReliableReceiverBuffers<SENDERS> m_streams; ///< The stream of the receiver
    /** @brief Given to run(), used by its thread only */
    void (*m_sleep)(std::uint32_t milliseconds){nullptr};
    /** @brief The time of start(): written before the thread of datalink starts, read by both */
    act::os::Clock::time_point m_origin;
    bool m_started{false};              ///< The manager started: used by the task of the test only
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

/** @brief The speed test as the programs build it: the window of its buffers holds the window of
 *         the UDP links of the speed test and that of the UART links */
using LinkSpeedTest = BasicLinkSpeedTest<>;

} // namespace quadrille::datalink
