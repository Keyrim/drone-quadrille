#pragma once

#include "link_speed_test.hpp"
#include "speed_report.hpp"
#include "speed_test_settings.hpp"

#include "datalink/constants/datalink_constants.hpp"
#include "datalink/models/datalink_buffers.hpp"
#include "datalink/models/datalink_counters.hpp"
#include "datalink/models/link_config.hpp"
#include "datalink/models/node_identity.hpp"
#include "datalink/services/datalink_manager.hpp"
#include "datalink/services/node_watch.hpp"
#include "datalink/types/datalink_wake_up.hpp"
#include "datalink/types/node_id.hpp"
#include "datalink/types/node_id_text.hpp"
#include "datalink/types/node_type.hpp"
#include "diag/services/diag_manager.hpp"
#include "diag/services/logger.hpp"
#include "time/services/time_manager.hpp"
#include "time/types/clocks.hpp"

#include <act_ao/abs_active_object.hpp>
#include <act_os/clock.hpp>
#include <act_timer/abs_timer_manager.hpp>

#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string_view>

namespace quadrille::datalink
{

/** @brief What a LinkRelayNode saw */
struct LinkRelayResult
{
    bool endsMet; ///< A node of each type of the ends of CHAIN appeared within peerWaitMs
    /** @brief The messages of the ends it gave to the route of another node, as its node layer
     *         counts them (NodeLayerCounters::relayed): those the link of the route refused
     *         included, counted in linkRefused too */
    std::uint32_t relayed;
};

/**
 * @brief The relay of the speed test on the path CHAIN: one node of datalink between the two
 *        ends, over two links, under the clocks, the time and the diag given, which sends and
 *        takes nothing of its own, relays the records and the acknowledgements of the ends, and
 *        logs its counters
 *
 * start() starts a manager over the two links; the program then starts its object. run():
 * 1. waits for a node of each type of the ends of CHAIN (ENDS), logging a line every
 *    LinkSpeedTest::WAIT_LINE_MS; past peerWaitMs, unless it is 0, it reports the ends not met;
 * 2. once both appeared, it runs until its node layer gave nothing new to a route for
 *    LinkSpeedTest::IDLE_END_MS, or LinkSpeedTest::RUN_BOUND_MS after they appeared;
 * 3. it logs its report through the logger `relay`, one fact per line, in integers: the messages
 *    given to a route, those the link refused included, and for how long, the counters of the
 *    manager for each link and for its node layer (speed_report.hpp), linkRefused among them;
 *    then a last line, `relay: done` or `relay: ends not met`.
 *
 * It grades nothing: the ends do (LinkSpeedTest).
 *
 * @note No GoogleTest and no allocation: the program of the Wi-Fi module runs it, as the unit test
 *       does on the laptop. start() and run() are called once, and run() returns with the manager
 *       still running: the ends may still wait for the acknowledgements of their last records.
 *       stop(), then the stop of the object, stops it; on a board, a static of the program, never
 *       destroyed.
 */
class LinkRelayNode
{
  public:
    /** @brief The types of the two ends of CHAIN, which the relay waits for */
    static constexpr std::array<NodeType, 2> ENDS{NodeType::FLIGHT_CONTROLLER, NodeType::BACKEND};

    static_assert(speedTestPeer(ENDS[0], SpeedTestPath::CHAIN) == ENDS[1] &&
                      speedTestPeer(ENDS[1], SpeedTestPath::CHAIN) == ENDS[0],
                  "ENDS must be the two ends of CHAIN (speed_test_settings.hpp)");

  public:
    /**
     * @brief Constructor; nothing runs until start()
     * @param clocks The clocks of datalink, started before start(); each must outlive the relay
     * @param time The display offset of the node, for datalink, started before start(); must
     *             outlive the relay
     * @param diag The logs, started before start(); must outlive the relay
     * @param thread The thread of datalink of the node, started by the program once start()
     *               succeeded; must outlive the relay
     * @param links The two links, towards each end, with the timing of each; each must outlive
     *              the relay
     * @param self What this node is: its identity, its type and its start number
     * @param peerWaitMs The longest wait for the two ends, in milliseconds; 0 waits for ever
     */
    LinkRelayNode(time::Clocks clocks,
                  time::TimeManager &time,
                  diag::DiagManager &diag,
                  act::ao::AbsActiveObject<DatalinkWakeUp> &thread,
                  std::array<LinkConfig, 2> links,
                  NodeIdentity self,
                  std::uint32_t peerWaitMs)
        : m_system(clocks.system),
          m_peerWaitMs(peerWaitMs),
          m_logger(diag.createLogger("relay")),
          m_links(links),
          m_manager(clocks, time, diag, thread, m_links, self, m_buffers.storage())
    {
    }

    /** @brief Stop the manager, then the watches go; the object is stopped before */
    ~LinkRelayNode()
    {
        stop();
    }

    LinkRelayNode(const LinkRelayNode &) = delete;
    LinkRelayNode(LinkRelayNode &&) = delete;
    LinkRelayNode &operator=(const LinkRelayNode &) = delete;
    LinkRelayNode &operator=(LinkRelayNode &&) = delete;

  public:
    /**
     * @brief Start the manager; called once, before the object starts
     * @return True when it started; else the reason is logged
     */
    [[nodiscard]] bool start()
    {
        m_origin = m_system.now();
        m_started = m_manager.init();
        if (!m_started)
        {
            m_logger.error() << "relay: datalink did not start";
        }
        return m_started;
    }

    /** @return The manager, the handler of the object */
    [[nodiscard]] DatalinkManager &manager()
    {
        return m_manager;
    }

    /**
     * @brief Run the relay, then log its report; called once, once the object is started
     * @param sleep Blocks the calling task for about the time asked, and for one tick at least,
     *              so that the tasks of lower priority run (datalink, the receive of the links)
     * @return Whether the ends appeared, and the messages relayed; all false and zero when
     *         datalink did not start
     */
    [[nodiscard]] LinkRelayResult run(void (*sleep)(std::uint32_t milliseconds))
    {
        m_sleep = sleep;
        LinkRelayResult result{};
        if (!m_started)
        {
            return result;
        }
        const Watches &watches = m_watches.emplace(m_manager, m_logger);

        result.endsMet = waitForEnds(watches);
        if (!result.endsMet)
        {
            report(0);
            m_logger.info() << "relay: ends not met";
            return result;
        }
        const std::uint32_t metMs = elapsedMs();
        std::uint32_t relayed = m_manager.counters().node.relayed;
        std::uint32_t lastMovedMs = metMs;
        while (true)
        {
            const std::uint32_t nowMs = elapsedMs();
            const std::uint32_t current = m_manager.counters().node.relayed;
            if (current != relayed)
            {
                relayed = current;
                lastMovedMs = nowMs;
            }
            if (nowMs >= lastMovedMs + LinkSpeedTest::IDLE_END_MS ||
                nowMs >= metMs + LinkSpeedTest::RUN_BOUND_MS)
            {
                break;
            }
            m_sleep(POLL_MS);
        }
        result.relayed = relayed;
        report(lastMovedMs - metMs);
        m_logger.info() << "relay: done";
        return result;
    }

    /** @brief Stop the manager; once the object is stopped, the watches may go. Nothing when not
     *         started */
    void stop()
    {
        m_manager.stop();
    }

  private:
    /** @brief The watch of the nodes of the type of an end, which tells when the first appears */
    class EndWatch
    {
      public:
        /**
         * @brief Make the watch, linked
         * @param manager The manager of the relay, started; must outlive the watch
         * @param logger The logger of the relay; must outlive the watch
         * @param type The type of the end
         */
        EndWatch(DatalinkManager &manager, const diag::Logger &logger, NodeType type)
            : m_logger(logger),
              m_type(type),
              m_watch(manager.watchNodes<&EndWatch::onAppeared, &EndWatch::onLost>(*this, type))
        {
        }

        ~EndWatch() = default;
        EndWatch(const EndWatch &) = delete;
        EndWatch(EndWatch &&) = delete;
        EndWatch &operator=(const EndWatch &) = delete;
        EndWatch &operator=(EndWatch &&) = delete;

        /**
         * @brief Tell whether a node of the type appeared
         * @return True once one did, even lost since
         */
        [[nodiscard]] bool met() const
        {
            return m_met.load();
        }

      private:
        /** @brief A node of the type appears: the first is the end; in the thread of datalink */
        void onAppeared(NodeId node)
        {
            const bool metBefore = m_met.exchange(true);
            m_logger.info() << "relay: " << nodeTypeName(m_type)
                            << (metBefore ? " appeared again or another one: " : " met: ")
                            << NodeIdText{node}.text();
        }

        /** @brief A node of the type is lost: what it sends and what goes to it waits; in the
         *         thread of datalink */
        void onLost(NodeId node)
        {
            m_logger.warning() << "relay: " << nodeTypeName(m_type)
                               << " lost: " << NodeIdText{node}.text();
        }

        const diag::Logger &m_logger;
        NodeType m_type;
        std::atomic<bool> m_met{false}; ///< Written by the thread of datalink
        NodeWatch m_watch;              ///< Last: gone first
    };

    /** @brief The watches of the two ends, made once the manager is started */
    struct Watches
    {
        /** @brief Make them, linked */
        Watches(DatalinkManager &manager, const diag::Logger &logger)
            : first(manager, logger, ENDS[0]),
              second(manager, logger, ENDS[1])
        {
        }

        EndWatch first;  ///< Of the first end
        EndWatch second; ///< Of the second end
    };

    /** @brief The nodes of the table: the two ends, and one more for each that restarts with a
     *         new identity before the old one is lost */
    static constexpr std::size_t NODES = 4;
    static constexpr std::size_t NEIGHBOURS = 1; ///< Each link has one other end
    /** @brief The DATA in flight on each link layer: the window of its one neighbour */
    static constexpr std::size_t IN_FLIGHT = NEIGHBOURS * MAX_IN_FLIGHT_PER_NEIGHBOUR;
    /** @brief The blocks queued for the thread: on the link of each end, a window of DATA of the
     *         end and the ACK of a window of its own */
    static constexpr std::size_t RECEIVED = ENDS.size() * 2 * MAX_IN_FLIGHT_PER_NEIGHBOUR;
    static constexpr std::uint32_t POLL_MS = 10; ///< The period of the waits for a condition
    /** @brief The pause after each line of the report: a sink that drops the lines it cannot hold
     *         keeps each */
    static constexpr std::uint32_t LINE_PAUSE_MS = 10;
    /** @brief Written at the start of the lines of the counters of each link */
    static constexpr std::array<std::string_view, 2> LINK_PREFIXES{"link 0, ", "link 1, "};

    /**
     * @brief Wait for the two ends, logging a line every LinkSpeedTest::WAIT_LINE_MS
     * @param watches The watches of the ends
     * @return True once both appeared, false past peerWaitMs, unless it is 0
     */
    [[nodiscard]] bool waitForEnds(const Watches &watches) const
    {
        std::uint32_t nextLineMs = LinkSpeedTest::WAIT_LINE_MS;
        while (!watches.first.met() || !watches.second.met())
        {
            const std::uint32_t waitedMs = elapsedMs();
            if (m_peerWaitMs != 0 && waitedMs >= m_peerWaitMs)
            {
                return false;
            }
            if (waitedMs >= nextLineMs)
            {
                m_logger.info() << "relay: waiting for the " << nodeTypeName(ENDS[0])
                                << (watches.first.met() ? " (met)" : "") << " and the "
                                << nodeTypeName(ENDS[1]) << (watches.second.met() ? " (met)" : "")
                                << ", ms " << waitedMs;
                nextLineMs += LinkSpeedTest::WAIT_LINE_MS;
            }
            m_sleep(POLL_MS);
        }
        return true;
    }

    /**
     * @brief Log the report, one fact per line, in integers
     * @param relayMs From the ends met to the last message given to a route, in milliseconds
     */
    void report(std::uint32_t relayMs) const
    {
        const auto counterLine = [this](const auto &...parts) { line(parts...); };
        const DatalinkCounters counters = m_manager.counters();
        line("relay: messages given to a route, those the link refused included ",
             counters.node.relayed);
        line("relay: ms from the ends met to the last message given to a route ", relayMs);
        for (std::size_t link = 0; link < LINK_PREFIXES.size(); ++link)
        {
            speed::reportLinkCounters(counters, link, LINK_PREFIXES.at(link), counterLine);
        }
        speed::reportNodeCounters(counters, counterLine);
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

    act::timer::AbsTimerManager &m_system; ///< The system clock
    const std::uint32_t m_peerWaitMs;
    diag::Logger m_logger;
    std::array<LinkConfig, 2> m_links;
    DatalinkBuffers<2, NODES, NEIGHBOURS, IN_FLIGHT, RECEIVED> m_buffers;
    DatalinkManager m_manager;
    /** @brief Given to run(), used by its thread only */
    void (*m_sleep)(std::uint32_t milliseconds){nullptr};
    /** @brief The time of start(), read by the task of the relay only */
    act::os::Clock::time_point m_origin;
    bool m_started{false}; ///< The manager started: used by the task of the relay only
    /** @brief Last: gone first, once the manager is stopped */
    std::optional<Watches> m_watches;
};

} // namespace quadrille::datalink
