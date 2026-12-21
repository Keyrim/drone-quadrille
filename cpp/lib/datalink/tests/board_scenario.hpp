#pragma once

#include "memory_link.hpp"
#include "test_messages.hpp" // IWYU pragma: keep

#include "datalink/constants/datalink_constants.hpp"
#include "datalink/constants/link_timings.hpp"
#include "datalink/models/datalink_buffers.hpp"
#include "datalink/models/datalink_counters.hpp"
#include "datalink/models/destination.hpp"
#include "datalink/models/link_config.hpp"
#include "datalink/models/reliable_receive_state.hpp"
#include "datalink/models/reliable_receiver_buffers.hpp"
#include "datalink/models/reliable_sender_buffers.hpp"
#include "datalink/models/reliable_sender_storage.hpp"
#include "datalink/services/datalink_manager.hpp"
#include "datalink/services/message_watch.hpp"
#include "datalink/services/node_watch.hpp"
#include "datalink/services/one_of_type_sender.hpp"
#include "datalink/services/reliable_receiver.hpp"
#include "datalink/services/reliable_sender_base.hpp"
#include "datalink/types/datalink_wake_up.hpp"
#include "datalink/types/neighbour.hpp"
#include "datalink/types/node_id.hpp"
#include "datalink/types/node_type.hpp"
#include "diag/constants/log_constants.hpp"
#include "diag/services/abs_log_sink.hpp"
#include "diag/services/diag_manager.hpp"
#include "test_messages.pb.h"
#include "time/services/time_manager.hpp"
#include "time/types/clocks.hpp"

#include <act_ao/abs_active_object.hpp>
#include <act_timer/abs_timer_manager.hpp>

#include <algorithm>
#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <iterator>
#include <optional>
#include <string_view>

namespace quadrille::datalink
{

/** @brief What BoardScenario measured: read by the check of each board, and by its unit test */
struct BoardScenarioResults
{
    std::uint32_t done;             ///< 1 once the scenario is over
    std::uint32_t groundReceived;   ///< TestGround values the ground took, each counted once
    std::uint32_t groundDuplicates; ///< TestGround values the ground took again
    std::uint32_t ackedReceived;    ///< TestAcked values the ground received, each counted once
    std::uint32_t ackedDuplicates;  ///< TestAcked values the ground received again
    /** @brief Sends the senders of the drone refused, their buffer full: TestGround, and the
     *         lines of log */
    std::uint32_t refusedFull;
    /** @brief Lines of log the ground took, sent by the sink of the scenario through the drone;
     *         at least one, the drone appeared */
    std::uint32_t logReceived;
    /** @brief Times the drone lost the ground: at least once, as the hop to the ground is down
     *         longer than LOST_AFTER */
    std::uint32_t backendLost;
    /** @brief Blocks the gateway could not give to its next hop (NodeLayerCounters::linkRefused):
     *         while the hop to the ground is down, or its window is full; the records among them
     *         come again, as the reliable delivery sends them again. For information: 0 when every
     *         record the drone sent during the link down was already in flight on the hop when it
     *         went down, and failed there with no ACK */
    std::uint32_t relayDropped;
    /** @brief From the hop to the ground back up to the last record received, in milliseconds,
     *         to the period of the polls */
    std::uint32_t drainMs;
    /** @brief The least stack the thread of the drone left free, in the unit of the stacks of the
     *         board; filled by the program of the board once run() returns, 0 on the laptop */
    std::uint32_t droneStackFree;
};

/**
 * @brief The scenario of the checks on the boards, and of its unit test on the laptop: three
 *        nodes of datalink, drone - gateway - ground, over two pairs of MemoryLink framed as on a
 *        UART, with UART_TIMING, each node in its own active object, under the clocks, the time
 *        and the diag given
 *
 * start() joins and starts the links and the managers; the program then starts the three objects,
 * and calls run().
 *
 * run() makes the nodes meet, then the drone sends:
 * 1. ACKED_MESSAGES TestAcked to the ground, one per SEND_PERIOD_MS, and waits for them;
 * 2. the first half of RELIABLE_MESSAGES TestGround, through its OneOfTypeSender, one per
 *    SEND_PERIOD_MS, and waits for them;
 * 3. the other half while the hop gateway - ground is down, for LINK_DOWN_MS;
 * then the hop comes back, and run() waits for every record.
 *
 * Every end of both hops loses one frame in LOSE_ONE_FRAME_IN from the start: a bit flipped,
 * caught by the CRC of the end that receives it. The link layers send each lost DATA again.
 *
 * Each line of log of the three nodes goes to the ground too, through an OneOfTypeSender of the
 * drone, as the sink of diag that sends to the ground does on a drone: a log of datalink in its own
 * thread then goes down to a record encoded, the deepest chain of a task of datalink, which the
 * stacks measured by the checks of the boards hold.
 *
 * The TestAcked go before the records and before the link down, on purpose. A relay whose next
 * hop is down, or whose window to it is full, drops the message, counted in relayDropped; only the
 * reliable delivery sends a message again from end to end. A TestAcked relayed while the window of
 * the gateway is full of records, or while the hop is down, is lost for good: all of them arrive
 * only when nothing else fills the window of the relay.
 *
 * @note On a board, a static of the program, never destroyed: its managers live as long as the
 *       program. start() and run() are called once, by one task, start() before the objects start,
 *       so that every link is joined and started before a turn of datalink runs. On the laptop,
 *       stop(), then the stop of the objects, comes before the watches go.
 */
class BoardScenario
{
  public:
    static constexpr NodeId DRONE_ID = 0xD1;                ///< The identity of the drone
    static constexpr NodeId GATEWAY_ID = 0xC1;              ///< The identity of the gateway
    static constexpr NodeId GROUND_ID = 0xB1;               ///< The identity of the ground
    static constexpr std::uint32_t RELIABLE_MESSAGES = 200; ///< The TestGround the drone sends
    static constexpr std::uint32_t ACKED_MESSAGES = 50;     ///< The TestAcked the drone sends
    static constexpr std::size_t LOSE_ONE_FRAME_IN = 10; ///< Each end loses one frame in this many
    static constexpr std::uint32_t LINK_DOWN_MS = 2000;  ///< How long the hop to the ground is down
    static constexpr std::uint32_t SEND_PERIOD_MS = 20;  ///< The pause between two messages sent
    /** @brief The records the sender of the drone holds: those sent while the hop is down, half
     *         of RELIABLE_MESSAGES, and those not acknowledged yet, with a margin */
    static constexpr std::size_t SLOTS = 128;

  public:
    /**
     * @brief Constructor; nothing runs until start()
     * @param clocks The clocks of datalink and of the lines of log sent, started; each must outlive
     *               the scenario
     * @param time The display offset of the nodes, started; must outlive the scenario
     * @param diag The logs, started, with a place for a sink added; must outlive the scenario, and
     *             log nothing once it is gone: run() adds a sink of the scenario to it
     * @param drone The thread of the drone, started by the program once start() succeeded; must
     *              outlive the scenario
     * @param gateway The thread of the gateway, the same
     * @param ground The thread of the ground, the same
     */
    BoardScenario(time::Clocks clocks,
                  time::TimeManager &time,
                  diag::DiagManager &diag,
                  act::ao::AbsActiveObject<DatalinkWakeUp> &drone,
                  act::ao::AbsActiveObject<DatalinkWakeUp> &gateway,
                  act::ao::AbsActiveObject<DatalinkWakeUp> &ground)
        : m_clocks(clocks),
          m_diag(diag),
          m_drone(clocks,
                  time,
                  diag,
                  drone,
                  m_droneLinks,
                  {.id = DRONE_ID, .type = NodeType::FLIGHT_CONTROLLER, .start = DRONE_START},
                  m_droneBuffers.storage()),
          m_gateway(clocks,
                    time,
                    diag,
                    gateway,
                    m_gatewayLinks,
                    {.id = GATEWAY_ID, .type = NodeType::GATEWAY, .start = GATEWAY_START},
                    m_gatewayBuffers.storage()),
          m_ground(clocks,
                   time,
                   diag,
                   ground,
                   m_groundLinks,
                   {.id = GROUND_ID, .type = NodeType::BACKEND, .start = GROUND_START},
                   m_groundBuffers.storage())
    {
    }

    /** @brief Stop the managers, then the watches go; the objects are stopped before */
    ~BoardScenario()
    {
        stop();
    }

    BoardScenario(const BoardScenario &) = delete;
    BoardScenario(BoardScenario &&) = delete;
    BoardScenario &operator=(const BoardScenario &) = delete;
    BoardScenario &operator=(BoardScenario &&) = delete;

  public:
    /**
     * @brief Join and start the links, then the three managers; called once, before the objects
     *        start
     * @return True when the three managers started; the program then starts the objects
     */
    [[nodiscard]] bool start()
    {
        // Framed as on a UART, one frame in LOSE_ONE_FRAME_IN lost, before a turn runs.
        MemoryLink::Connect(m_droneLink, m_gatewayDroneSide);
        MemoryLink::Connect(m_gatewayGroundSide, m_groundLink);
        for (MemoryLink *end :
             {&m_droneLink, &m_gatewayDroneSide, &m_gatewayGroundSide, &m_groundLink})
        {
            end->setFramed(true);
            end->flipBitEvery(LOSE_ONE_FRAME_IN);
        }
        m_started = m_ground.init() && m_gateway.init() && m_drone.init();
        return m_started;
    }

    /** @return The manager of the drone, the handler of its object */
    [[nodiscard]] DatalinkManager &drone()
    {
        return m_drone;
    }

    /** @return The manager of the gateway, the handler of its object */
    [[nodiscard]] DatalinkManager &gateway()
    {
        return m_gateway;
    }

    /** @return The manager of the ground, the handler of its object */
    [[nodiscard]] DatalinkManager &ground()
    {
        return m_ground;
    }

    /**
     * @brief Run the scenario; called once, once the objects are started
     * @param sleep Waits in the calling task
     * @param results Filled as the scenario goes, `done` last; droneStackFree is left to the
     *                caller
     */
    void run(void (*sleep)(std::uint32_t milliseconds), volatile BoardScenarioResults &results)
    {
        if (!m_started)
        {
            results.done = 1U;
            return;
        }
        Watches &watches = m_watches.emplace(*this);
        if (m_diag.addSink(watches.logs) != diag::DiagManager::AddSinkResult::OK)
        {
            results.done = 1U; // seen as nothing received
            return;
        }

        // A message to a node not heard yet is lost, and so is a message from a node the ground
        // has not heard yet: the drone and the ground hear each other first. Then the lines of
        // log of the meeting reach the ground, so that the TestAcked are alone on the hops.
        (void)WaitUntil(sleep, MEET_TIMEOUT_MS, [this] {
            return m_backendHeard.load() && m_droneHeard.load();
        });
        (void)WaitUntil(sleep, DELIVERY_TIMEOUT_MS, [this, &watches] {
            return m_logReceived.load() >= watches.logs.kept();
        });

        // The TestAcked, alone on the hops.
        const Destination toGround = Destination::ToNode(GROUND_ID);
        for (std::uint32_t value = 0; value < ACKED_MESSAGES; ++value)
        {
            const datalink_test_TestAcked message{.value = value};
            // A message not taken shows as a message not received.
            (void)sendUntilTaken(sleep, toGround, message);
            sleep(SEND_PERIOD_MS);
        }
        (void)WaitUntil(sleep, DELIVERY_TIMEOUT_MS, [this] {
            return m_ackedReceived.load() >= ACKED_MESSAGES;
        });

        // The first half of the records, the hop up.
        std::uint32_t value = 0;
        for (; value < RELIABLE_MESSAGES / 2; ++value)
        {
            // A record refused is counted in refusedFull.
            (void)watches.sender.send(datalink_test_TestGround{.value = value});
            sleep(SEND_PERIOD_MS);
        }
        (void)WaitUntil(sleep, DELIVERY_TIMEOUT_MS, [this, value] {
            return m_groundReceived.load() >= value;
        });

        // The other half, the hop to the ground down.
        m_gatewayGroundSide.setDown(true);
        m_groundLink.setDown(true);
        for (; value < RELIABLE_MESSAGES; ++value)
        {
            (void)watches.sender.send(datalink_test_TestGround{.value = value});
            sleep(LINK_DOWN_MS / (RELIABLE_MESSAGES / 2));
        }
        m_gatewayGroundSide.setDown(false);
        m_groundLink.setDown(false);
        const std::uint32_t drainMs = WaitUntil(sleep, DRAIN_TIMEOUT_MS, [this] {
            return m_groundReceived.load() >= RELIABLE_MESSAGES;
        });

        const DatalinkCounters gateway = m_gateway.counters();
        results.groundReceived = m_groundReceived.load();
        results.groundDuplicates = m_groundDuplicates.load();
        results.ackedReceived = m_ackedReceived.load();
        results.ackedDuplicates = m_ackedDuplicates.load();
        results.refusedFull = watches.sender.counters().refusedFull + watches.logs.refusedFull();
        results.logReceived = m_logReceived.load();
        results.backendLost = m_backendLost.load();
        results.relayDropped = gateway.node.linkRefused;
        results.drainMs = drainMs;
        results.done = 1U;
    }

    /** @brief Stop the three managers; once the objects are stopped, the watches may go. Nothing
     *         when not started */
    void stop()
    {
        m_drone.stop();
        m_gateway.stop();
        m_ground.stop();
    }

  private:
    /**
     * @brief A sink of the logs that sends each line to the ground through an OneOfTypeSender of
     *        the drone, a TestLog of the size of a line of log, as the sink of diag that sends to
     *        the ground does
     * @note Called from the thread of each node, its lock released, as the logs of datalink are.
     */
    class LogsToGround final : public diag::AbsLogSink
    {
      public:
        /**
         * @brief Constructor: links its sender in the drone
         * @param clocks The clocks, the system one for the time of each line; must outlive the
         *               sink
         * @param drone The manager of the drone, started; must outlive the sink
         * @param storage The stream and the places of the lines held; must outlive the sink
         */
        LogsToGround(time::Clocks clocks, DatalinkManager &drone, ReliableSenderStorage storage)
            : m_clocks(clocks),
              m_lines(drone, NodeType::BACKEND, storage)
        {
        }

        /** @brief Nothing to open; OK */
        [[nodiscard]] StartResult start() override
        {
            return StartResult::OK;
        }

        /** @brief Keep the line for the ground; one refused is counted in refusedFull */
        void write(std::string_view line) override
        {
            datalink_test_TestLog message = datalink_test_TestLog_init_zero;
            message.system_time_us = m_clocks.system.now().time_since_epoch().count();
            const std::size_t size = std::min(line.size(), diag::LINE_SIZE);
            std::ranges::copy(line.substr(0, size), std::begin(message.text));
            message.text[size] = '\0';
            if (m_lines.send(message) == ReliableSendResult::OK)
            {
                m_kept.fetch_add(1U);
            }
        }

        /**
         * @brief Get the lines kept for the ground
         * @return Their count since the sink was made
         */
        [[nodiscard]] std::uint32_t kept() const
        {
            return m_kept.load();
        }

        /**
         * @brief Get the lines its sender refused, its places full
         * @return Their count since the sink was made
         */
        [[nodiscard]] std::uint32_t refusedFull() const
        {
            return m_lines.counters().refusedFull;
        }

      private:
        static_assert(sizeof(datalink_test_TestLog::text) == diag::LINE_SIZE + 1,
                      "test_messages.options: TestLog.text max_size must be the size of a line "
                      "of log and its nul");

        time::Clocks m_clocks;
        OneOfTypeSender<datalink_test_TestLog> m_lines;
        std::atomic<std::uint32_t> m_kept{0};
    };

    /** @brief The watches and the senders of the scenario, made once the managers are started */
    struct Watches
    {
        /** @brief Make them, for the methods of the scenario */
        explicit Watches(BoardScenario &scenario)
            : backend(
                  scenario.m_drone
                      .watchNodes<&BoardScenario::onTargetAppeared, &BoardScenario::onBackendLost>(
                          scenario, NodeType::BACKEND)),
              drone(scenario.m_ground
                        .watchNodes<&BoardScenario::onDroneAppeared, &BoardScenario::onDroneLost>(
                            scenario, NodeType::FLIGHT_CONTROLLER)),
              acked(
                  scenario.m_ground.watchMessages<datalink_test_TestAcked, &BoardScenario::onAcked>(
                      scenario)),
              ground(scenario.m_ground
                         .receiveReliable<datalink_test_TestGround, &BoardScenario::onGround>(
                             scenario, scenario.m_groundStreams.streams())),
              logReceiver(
                  scenario.m_ground.receiveReliable<datalink_test_TestLog, &BoardScenario::onLog>(
                      scenario, scenario.m_logStreams.streams())),
              sender(scenario.m_drone, NodeType::BACKEND, scenario.m_slots.storage()),
              logs(scenario.m_clocks, scenario.m_drone, scenario.m_logSlots.storage())
        {
        }

        NodeWatch backend;                                ///< The drone hears the ground
        NodeWatch drone;                                  ///< The ground hears the drone
        MessageWatch acked;                               ///< The ground receives the TestAcked
        ReliableReceiver ground;                          ///< The ground takes the TestGround
        ReliableReceiver logReceiver;                     ///< The ground takes the TestLog
        OneOfTypeSender<datalink_test_TestGround> sender; ///< The drone sends the TestGround
        LogsToGround logs;                                ///< The drone sends the lines of log
    };

    /** @brief The start number of the drone: each node meets the others with a start of its own */
    static constexpr std::uint32_t DRONE_START = 1;
    static constexpr std::uint32_t GATEWAY_START = 2; ///< The start number of the gateway
    static constexpr std::uint32_t GROUND_START = 3;  ///< The start number of the ground
    /** @brief The address of the link of the drone */
    static constexpr Neighbour DRONE_ADDRESS = 1;
    /** @brief The address of the end of the gateway towards the drone */
    static constexpr Neighbour GATEWAY_DRONE_SIDE = 2;
    /** @brief The address of the end of the gateway towards the ground */
    static constexpr Neighbour GATEWAY_GROUND_SIDE = 3;
    /** @brief The address of the link of the ground */
    static constexpr Neighbour GROUND_ADDRESS = 4;
    static constexpr std::size_t NODES = 4;      ///< The table of each node: the three, and one
    static constexpr std::size_t NEIGHBOURS = 1; ///< Each end of a link has one other end
    /** @brief The DATA in flight on each link layer: the window of its one neighbour */
    static constexpr std::size_t IN_FLIGHT = NEIGHBOURS * MAX_IN_FLIGHT_PER_NEIGHBOUR;
    /** @brief The streams the ground receives of each type: one per node that sends it through the
     *         reliable delivery, the drone alone */
    static constexpr std::size_t SENDERS = 1;
    /** @brief The lines of log the drone holds: those of the nodes lost and appeared again while
     *         the hop is down, with a margin */
    static constexpr std::size_t LOG_SLOTS = 32;
    /** @brief The blocks the gateway and the ground queue: the windows of two links at once */
    static constexpr std::size_t RELAY_RECEIVED = 2 * MAX_IN_FLIGHT_PER_NEIGHBOUR;
    static constexpr std::uint32_t RETRY_PAUSE_MS = 20; ///< The wait before a refused send again
    static constexpr std::uint32_t POLL_MS = 20;        ///< The period of the waits for a result
    static constexpr std::uint32_t MEET_TIMEOUT_MS = 5'000;      ///< The wait for the nodes to meet
    static constexpr std::uint32_t DELIVERY_TIMEOUT_MS = 10'000; ///< The wait for a phase
    /** @brief The wait for the records once the hop is back: the drain measured in the unit tests
     *         is up to 11 s, when the relay drops what it cannot forward, with a margin */
    static constexpr std::uint32_t DRAIN_TIMEOUT_MS = 30'000;

    /**
     * @brief Wait until a condition holds, or a time passes
     * @return The milliseconds waited, to the period of the polls
     */
    template <class TCondition>
    static std::uint32_t WaitUntil(void (*sleep)(std::uint32_t milliseconds),
                                   std::uint32_t timeoutMs,
                                   TCondition condition)
    {
        std::uint32_t waited = 0;
        while (!condition() && waited < timeoutMs)
        {
            sleep(POLL_MS);
            waited += POLL_MS;
        }
        return waited;
    }

    /**
     * @brief Send a message, again after a pause while the drone has no place for it
     * @return true if the drone took it
     */
    template <class TMessage>
    bool sendUntilTaken(void (*sleep)(std::uint32_t milliseconds),
                        const Destination &destination,
                        const TMessage &message)
    {
        constexpr std::uint32_t maxTries = DELIVERY_TIMEOUT_MS / RETRY_PAUSE_MS;
        for (std::uint32_t tries = 0; tries < maxTries; ++tries)
        {
            if (m_drone.send(destination, message) == DatalinkManager::SendResult::OK)
            {
                return true;
            }
            sleep(RETRY_PAUSE_MS);
        }
        return false;
    }

    /** @brief The drone hears the ground; in the thread of the drone */
    void onTargetAppeared(NodeId /*node*/)
    {
        m_backendHeard.store(true);
    }

    /** @brief The drone loses the ground, as the hop goes down; in the thread of the drone */
    void onBackendLost(NodeId /*node*/)
    {
        m_backendLost.fetch_add(1U);
    }

    /** @brief The ground hears the drone; in the thread of the ground */
    void onDroneAppeared(NodeId /*node*/)
    {
        m_droneHeard.store(true);
    }

    /** @brief The ground loses the drone, as the hop goes down; in the thread of the ground */
    void onDroneLost(NodeId /*node*/)
    {
    }

    /** @brief The ground receives a TestAcked; in the thread of the ground */
    void onAcked(NodeId /*source*/, const datalink_test_TestAcked &message)
    {
        Count(m_ackedSeen, message.value, m_ackedReceived, m_ackedDuplicates);
    }

    /** @brief The ground takes a TestGround; in the thread of the ground */
    TakeResult onGround(NodeId /*source*/, const datalink_test_TestGround &message)
    {
        Count(m_reliableSeen, message.value, m_groundReceived, m_groundDuplicates);
        return TakeResult::OK;
    }

    /** @brief The ground takes a line of log; in the thread of the ground */
    TakeResult onLog(NodeId /*source*/, const datalink_test_TestLog & /*message*/)
    {
        m_logReceived.fetch_add(1U);
        return TakeResult::OK;
    }

    /** @brief Count a value as received, or as a duplicate when it came before */
    template <std::size_t COUNT>
    static void Count(std::array<bool, COUNT> &seen,
                      std::uint32_t value,
                      std::atomic<std::uint32_t> &received,
                      std::atomic<std::uint32_t> &duplicates)
    {
        if (value >= COUNT)
        {
            return; // never sent: not counted
        }
        if (seen.at(value))
        {
            duplicates.fetch_add(1U);
            return;
        }
        seen.at(value) = true;
        received.fetch_add(1U);
    }

    time::Clocks m_clocks;
    diag::DiagManager &m_diag;

    // The drone: one link, towards the gateway.
    MemoryLink m_droneLink{DRONE_ADDRESS};
    std::array<LinkConfig, 1> m_droneLinks{{{.link = &m_droneLink, .timing = UART_TIMING}}};
    DatalinkBuffers<1, NODES, NEIGHBOURS, IN_FLIGHT> m_droneBuffers;
    DatalinkManager m_drone;

    // The gateway: link 0 towards the drone, link 1 towards the ground.
    MemoryLink m_gatewayDroneSide{GATEWAY_DRONE_SIDE};
    MemoryLink m_gatewayGroundSide{GATEWAY_GROUND_SIDE};
    std::array<LinkConfig, 2> m_gatewayLinks{
        {{.link = &m_gatewayDroneSide, .timing = UART_TIMING},
         {.link = &m_gatewayGroundSide, .timing = UART_TIMING}}};
    DatalinkBuffers<2, NODES, NEIGHBOURS, IN_FLIGHT, RELAY_RECEIVED> m_gatewayBuffers;
    DatalinkManager m_gateway;

    // The ground: one link, towards the gateway.
    MemoryLink m_groundLink{GROUND_ADDRESS};
    std::array<LinkConfig, 1> m_groundLinks{{{.link = &m_groundLink, .timing = UART_TIMING}}};
    DatalinkBuffers<1, NODES, NEIGHBOURS, IN_FLIGHT, RELAY_RECEIVED> m_groundBuffers;
    DatalinkManager m_ground;

    ReliableSenderBuffers<1, SLOTS> m_slots;        ///< The records the drone holds
    ReliableSenderBuffers<1, LOG_SLOTS> m_logSlots; ///< The lines of log the drone holds
    /** @brief The streams of the ground for the TestGround */
    ReliableReceiverBuffers<SENDERS> m_groundStreams;
    /** @brief The streams of the ground for the TestLog */
    ReliableReceiverBuffers<SENDERS> m_logStreams;
    std::atomic<bool> m_backendHeard{false};              ///< Written by the thread of the drone
    std::atomic<bool> m_droneHeard{false};                ///< Written by the thread of the ground
    std::atomic<std::uint32_t> m_backendLost{0};          ///< Written by the thread of the drone
    std::array<bool, ACKED_MESSAGES> m_ackedSeen{};       ///< Used by the thread of the ground only
    std::array<bool, RELIABLE_MESSAGES> m_reliableSeen{}; ///< Used by the thread of the ground only
    std::atomic<std::uint32_t> m_ackedReceived{0};        ///< Written by the thread of the ground
    std::atomic<std::uint32_t> m_ackedDuplicates{0};      ///< Written by the thread of the ground
    std::atomic<std::uint32_t> m_groundReceived{0};       ///< Written by the thread of the ground
    std::atomic<std::uint32_t> m_groundDuplicates{0};     ///< Written by the thread of the ground
    std::atomic<std::uint32_t> m_logReceived{0};          ///< Written by the thread of the ground
    bool m_started{false}; ///< The managers started: used by the task of the scenario only
    /** @brief Last: gone first, once the managers are stopped */
    std::optional<Watches> m_watches;
};

} // namespace quadrille::datalink
