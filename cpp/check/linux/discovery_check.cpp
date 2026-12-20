// discovery-check: one node of datalink over UDP, on the port of the discovery, which knows no
// address in advance. datalink logs each node that appears or is lost, with its type and its
// identity; after the time given, the program prints the nodes up, and exits 0 when exactly the
// number of other nodes given are up. Several run at once, on the laptop or on machines of one
// network, to check that every node finds every other (docs/process/tests.md).
//
// Usage: discovery-check <backend|flight-controller|gateway> <expected> <seconds>

#include "datalink/constants/link_timings.hpp"
#include "datalink/linux/random_number.hpp"
#include "datalink/linux/udp_link.hpp"
#include "datalink/models/datalink_buffers.hpp"
#include "datalink/models/link_config.hpp"
#include "datalink/services/datalink_manager.hpp"
#include "datalink/services/node_watch.hpp"
#include "datalink/types/datalink_wake_up.hpp"
#include "datalink/types/node_id.hpp"
#include "datalink/types/node_id_text.hpp"
#include "datalink/types/node_type.hpp"
#include "diag/linux/stdout_log_sink.hpp"
#include "diag/services/diag_manager.hpp"
#include "time/linux/steady_clock_driver.hpp"
#include "time/services/time_manager.hpp"
#include "time/types/clocks.hpp"

#include <act_ao/active_object.hpp>
#include <act_timer/timer_manager.hpp>

// The POSIX signals, which <csignal> does not declare.
#include <signal.h> // NOLINT(modernize-deprecated-headers,hicpp-deprecated-headers)

#include <array>
#include <charconv>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <ctime>
#include <iostream>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <span>
#include <string_view>
#include <system_error>

namespace
{

using quadrille::datalink::NodeId;
using quadrille::datalink::NodeType;

constexpr std::size_t NODES = 16;      ///< The nodes heard at once
constexpr std::size_t NEIGHBOURS = 16; ///< The places of its link
constexpr std::size_t IN_FLIGHT = 16;  ///< The DATA in flight: it sends none of its own
/** @brief The blocks queued: each beacon of a node of the laptop comes once per interface */
constexpr std::size_t RECEIVED = 64;
constexpr std::size_t ARGUMENTS = 4; ///< The name of the program, then its three arguments
constexpr const char *USAGE =
    "usage: discovery-check <backend|flight-controller|gateway> <expected> <seconds>";

/** @brief The nodes up, of every type, as the watches tell them; read from any thread */
class NodesUp
{
  public:
    /** @brief A node of a type appeared */
    void appeared(NodeId node, NodeType type)
    {
        const std::scoped_lock guard{m_mutex};
        m_up.insert_or_assign(node, type);
    }

    /** @brief A node was lost */
    void lost(NodeId node)
    {
        const std::scoped_lock guard{m_mutex};
        m_up.erase(node);
    }

    /** @return Each node up, with its type */
    [[nodiscard]] std::map<NodeId, NodeType> nodes() const
    {
        const std::scoped_lock guard{m_mutex};
        return m_up;
    }

  private:
    mutable std::mutex m_mutex;
    std::map<NodeId, NodeType> m_up;
};

/** @brief The watch of the nodes of one type, which keeps them in the nodes up */
class TypeWatch
{
  public:
    TypeWatch(quadrille::datalink::DatalinkManager &datalink, NodeType type, NodesUp &up)
        : m_type(type),
          m_up(up),
          m_watch(datalink.watchNodes<&TypeWatch::onAppeared, &TypeWatch::onLost>(*this, type))
    {
    }

  private:
    void onAppeared(NodeId node)
    {
        m_up.appeared(node, m_type);
    }

    void onLost(NodeId node)
    {
        m_up.lost(node);
    }

    NodeType m_type;
    NodesUp &m_up;
    quadrille::datalink::NodeWatch m_watch;
};

/** @brief The type of node of a name, as the logs write it; none for another name */
std::optional<NodeType> typeNamed(std::string_view name)
{
    for (const NodeType type : {NodeType::FLIGHT_CONTROLLER, NodeType::GATEWAY, NodeType::BACKEND})
    {
        if (quadrille::datalink::nodeTypeName(type) == name)
        {
            return type;
        }
    }
    return std::nullopt;
}

/** @brief A count written in decimal digits only; none for another text */
std::optional<unsigned> countOf(std::string_view text)
{
    unsigned count = 0;
    const char *last = std::to_address(text.end());
    const auto [end, error] = std::from_chars(std::to_address(text.begin()), last, count);
    if (error != std::errc{} || end != last || text.empty())
    {
        return std::nullopt;
    }
    return count;
}

/**
 * @brief Block SIGINT and SIGTERM in this thread, and in each thread it makes from now on, so
 *        that main() waits for them
 * @return The signals blocked
 */
sigset_t blockStopSignals()
{
    sigset_t signals{};
    sigemptyset(&signals);
    sigaddset(&signals, SIGINT);
    sigaddset(&signals, SIGTERM);
    pthread_sigmask(SIG_BLOCK, &signals, nullptr);
    return signals;
}

} // namespace

int main(int argc, char **argv)
{
    // Before any thread is made: each one inherits the mask.
    const sigset_t stopSignals = blockStopSignals();

    // The managers in the order of their dependencies, each used once its init() succeeded
    // (CPP-21). Both clocks are real time. The timers first, the one clock of datalink, for both
    // uses: a thread that does not start is the one exception of the laptop (CPP-5).
    act::timer::TimerManager timers;
    try
    {
        timers.start({.name = "timers"});
    }
    catch (const std::system_error &)
    {
        // No logs yet: they read the time.
        std::cerr << "discovery-check: the thread of the timers did not start\n";
        return EXIT_FAILURE;
    }
    quadrille::time::SteadyClockDriver systemClockDriver;
    quadrille::time::SteadyClockDriver logicalClockDriver;
    quadrille::time::TimeManager time{systemClockDriver, logicalClockDriver};
    if (!time.init())
    {
        return EXIT_FAILURE;
    }
    time.setDisplayOffset(systemClockDriver.displayOffsetFromOs());

    quadrille::diag::StdoutLogSink console;
    quadrille::diag::DiagManager diag{time, console};
    if (!diag.init())
    {
        return EXIT_FAILURE;
    }

    const std::span<char *> args{argv, static_cast<std::size_t>(argc)};
    const std::optional<NodeType> type =
        args.size() == ARGUMENTS ? typeNamed(args[1]) : std::nullopt;
    const std::optional<unsigned> expected =
        args.size() == ARGUMENTS ? countOf(args[2]) : std::nullopt;
    const std::optional<unsigned> seconds =
        args.size() == ARGUMENTS ? countOf(args[3]) : std::nullopt;
    if (!type.has_value() || !expected.has_value() || !seconds.has_value())
    {
        diag.rootLogger().error() << USAGE;
        return EXIT_FAILURE;
    }

    // The data link: one link, on the port of the discovery, with no address known in advance.
    // Its thread is made before it, which posts to it.
    act::ao::ActiveObject<quadrille::datalink::DatalinkWakeUp,
                          quadrille::datalink::DatalinkManager::QUEUE_CAPACITY>
        thread;
    quadrille::datalink::UdpLink link{diag, QUADRILLE_DATALINK_PORT};
    const std::array<quadrille::datalink::LinkConfig, 1> links{
        {{.link = &link, .timing = quadrille::datalink::UDP_TIMING}}};
    quadrille::datalink::DatalinkBuffers<1, NODES, NEIGHBOURS, IN_FLIGHT, RECEIVED> buffers;
    const NodeId id = quadrille::datalink::drawRandomNumber();
    quadrille::datalink::DatalinkManager datalink{
        quadrille::time::Clocks{.system = timers, .logical = timers},
        time,
        diag,
        thread,
        links,
        {.id = id,
         .type = *type,
         .start = static_cast<std::uint32_t>(quadrille::datalink::drawRandomNumber())},
        buffers.storage()};
    if (!datalink.init())
    {
        return EXIT_FAILURE;
    }
    try
    {
        thread.start(datalink, {.name = "datalink"});
    }
    catch (const std::system_error &)
    {
        datalink.stop();
        diag.rootLogger().error() << "the thread of datalink did not start";
        return EXIT_FAILURE;
    }
    NodesUp up;
    const TypeWatch flightControllers{datalink, NodeType::FLIGHT_CONTROLLER, up};
    const TypeWatch gateways{datalink, NodeType::GATEWAY, up};
    const TypeWatch backends{datalink, NodeType::BACKEND, up};
    diag.rootLogger().info() << "discovery-check started: "
                             << quadrille::datalink::nodeTypeName(*type) << ' '
                             << quadrille::datalink::NodeIdText{id}.text() << ", data port "
                             << link.dataPort() << ", " << *expected << " others expected within "
                             << *seconds << " s";

    // The threads of the timers and of the data link do the work for the time given, or until
    // SIGINT or SIGTERM.
    const timespec wait{.tv_sec = static_cast<std::time_t>(*seconds), .tv_nsec = 0};
    sigtimedwait(&stopSignals, nullptr, &wait);
    // Before the watches go: datalink, then its thread, whose last turn ends in stop(). Nothing
    // changes the nodes up once both return.
    datalink.stop();
    thread.stop();

    const std::map<NodeId, NodeType> nodes = up.nodes();
    diag.rootLogger().info() << nodes.size() << " nodes up, " << *expected << " expected";
    for (const auto &[node, nodeType] : nodes)
    {
        diag.rootLogger().info() << "up: " << quadrille::datalink::nodeTypeName(nodeType) << ' '
                                 << quadrille::datalink::NodeIdText{node}.text();
    }
    const bool passed = nodes.size() == *expected;
    diag.rootLogger().info() << "discovery-check: " << (passed ? "PASSED" : "FAILED");
    return passed ? EXIT_SUCCESS : EXIT_FAILURE;
}
