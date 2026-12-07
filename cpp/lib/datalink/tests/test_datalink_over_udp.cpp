#include "test_messages.hpp" // IWYU pragma: keep

#include "datalink/constants/datalink_constants.hpp"
#include "datalink/constants/link_timings.hpp"
#include "datalink/linux/random_number.hpp"
#include "datalink/linux/thread_datalink_driver.hpp"
#include "datalink/linux/udp_link.hpp"
#include "datalink/models/datalink_buffers.hpp"
#include "datalink/models/destination.hpp"
#include "datalink/models/link_config.hpp"
#include "datalink/models/node_identity.hpp"
#include "datalink/services/datalink_manager.hpp"
#include "datalink/services/message_watch.hpp"
#include "datalink/services/node_watch.hpp"
#include "datalink/types/neighbour.hpp"
#include "datalink/types/node_id.hpp"
#include "datalink/types/node_type.hpp"
#include "diag/services/abs_log_sink.hpp"
#include "diag/services/diag_manager.hpp"
#include "test_messages.pb.h"
#include "time/linux/steady_clock_driver.hpp"
#include "time/services/time_manager.hpp"

#include <gtest/gtest.h>
#include <netinet/in.h>

#include <array>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <optional>
#include <string_view>
#include <vector>

namespace quadrille::datalink
{
namespace
{

    using std::chrono_literals::operator""s;
    using SendResult = DatalinkManager::SendResult;

    constexpr NodeId DRONE_ID = 0xD1;
    constexpr NodeId GROUND_ID = 0xB1;
    constexpr std::size_t NODES = 4;
    constexpr std::size_t KEPT = 4;
    constexpr std::uint32_t VALUE = 7;

    /** @brief Throws the lines away: the lines of the threads of the nodes are not read */
    class NullLogSink : public diag::AbsLogSink
    {
      public:
        [[nodiscard]] StartResult start() override
        {
            return StartResult::OK;
        }

        void write(std::string_view /*line*/) override
        {
        }
    };

    /** @brief One node on real threads: its logs, its thread, its link over UDP and its manager */
    class UdpNode
    {
      public:
        UdpNode(time::TimeManager &time, NodeIdentity self, std::optional<Neighbour> fixedNeighbour)
            : m_diag(time, m_sink),
              m_link(m_diag, 0, fixedNeighbour),
              m_manager(time, m_diag, m_driver, m_links, self, m_buffers.storage())
        {
        }

        /** @brief Start the logs then datalink; @return true if both started */
        [[nodiscard]] bool start()
        {
            return m_diag.init() && m_manager.init();
        }

        DatalinkManager &manager()
        {
            return m_manager;
        }

        /** @brief Stop datalink; the watches and senders of the node may then be destroyed */
        void stop()
        {
            m_manager.stop();
        }

        [[nodiscard]] std::uint16_t port() const
        {
            return m_link.localPort();
        }

      private:
        NullLogSink m_sink;
        diag::DiagManager m_diag;
        ThreadDatalinkDriver m_driver;
        UdpLink m_link;
        std::array<LinkConfig, 1> m_links{{{.link = &m_link, .timing = UDP_TIMING}}};
        DatalinkBuffers<1, NODES, KEPT, KEPT * MAX_IN_FLIGHT_PER_NEIGHBOUR, KEPT> m_buffers;
        DatalinkManager m_manager;
    };

    /** @brief Keeps the values of the acknowledged messages its watch is given, in its thread */
    class Receiver
    {
      public:
        explicit Receiver(DatalinkManager &manager)
            : m_watch(manager.watchMessages<datalink_test_TestAcked, &Receiver::onMessage>(*this))
        {
        }

        /** @brief Wait for count values; @return false after 2 s */
        bool waitFor(std::size_t count)
        {
            std::unique_lock guard{m_mutex};
            return m_changed.wait_for(guard, 2s, [&] { return m_values.size() >= count; });
        }

        std::vector<std::uint32_t> values()
        {
            const std::scoped_lock guard{m_mutex};
            return m_values;
        }

      private:
        void onMessage(NodeId /*source*/, const datalink_test_TestAcked &message)
        {
            const std::scoped_lock guard{m_mutex};
            m_values.push_back(message.value);
            m_changed.notify_all();
        }

        std::mutex m_mutex;
        std::condition_variable m_changed;
        std::vector<std::uint32_t> m_values;
        MessageWatch m_watch;
    };

    /** @brief Tells, from its thread, when a node of a type has been heard: a message sent before
     *         is lost */
    class Heard
    {
      public:
        Heard(DatalinkManager &manager, NodeType type)
            : m_watch(manager.watchNodes<&Heard::onAppeared, &Heard::onLost>(*this, type))
        {
        }

        /** @brief Wait for a node; @return false after 2 s */
        bool wait()
        {
            std::unique_lock guard{m_mutex};
            return m_changed.wait_for(guard, 2s, [&] { return m_heard; });
        }

      private:
        void onAppeared(NodeId /*node*/)
        {
            const std::scoped_lock guard{m_mutex};
            m_heard = true;
            m_changed.notify_all();
        }

        void onLost(NodeId /*node*/)
        {
        }

        std::mutex m_mutex;
        std::condition_variable m_changed;
        bool m_heard{false};
        NodeWatch m_watch;
    };

    /** @brief Stops the managers it is given when the test ends, before the watches they serve
     *         are destroyed */
    class StopOnExit
    {
      public:
        StopOnExit(UdpNode &first, UdpNode &second)
            : m_first(first),
              m_second(second)
        {
        }

        ~StopOnExit()
        {
            m_first.stop();
            m_second.stop();
        }

        StopOnExit(const StopOnExit &) = delete;
        StopOnExit(StopOnExit &&) = delete;
        StopOnExit &operator=(const StopOnExit &) = delete;
        StopOnExit &operator=(StopOnExit &&) = delete;

      private:
        UdpNode &m_first;
        UdpNode &m_second;
    };

    TEST(DatalinkOverUdp, TwoManagersExchangeAnAcknowledgedMessage)
    {
        time::SteadyClockDriver system;
        time::SteadyClockDriver logical;
        time::TimeManager time{system, logical};
        ASSERT_TRUE(time.init());
        // The ground is started first: the drone reaches the port the OS picked for it.
        UdpNode ground{time,
                       {.id = GROUND_ID,
                        .type = NodeType::BACKEND,
                        .start = static_cast<std::uint32_t>(drawRandomNumber())},
                       std::nullopt};
        ASSERT_TRUE(ground.start());
        Receiver receiver{ground.manager()};
        UdpNode drone{time,
                      {.id = DRONE_ID,
                       .type = NodeType::FLIGHT_CONTROLLER,
                       .start = static_cast<std::uint32_t>(drawRandomNumber())},
                      UdpLink::NeighbourOf(INADDR_LOOPBACK, ground.port())};
        ASSERT_TRUE(drone.start());
        Heard backendHeard{drone.manager(), NodeType::BACKEND};
        // Declared after the watches, so it runs first: nothing calls them once it goes.
        const StopOnExit stopper{drone, ground};
        ASSERT_TRUE(backendHeard.wait());
        datalink_test_TestAcked message = datalink_test_TestAcked_init_zero;
        message.value = VALUE;

        EXPECT_EQ(drone.manager().send(Destination::EveryNodeOf(NodeType::BACKEND), message),
                  SendResult::OK);

        ASSERT_TRUE(receiver.waitFor(1));
        EXPECT_EQ(receiver.values(), std::vector<std::uint32_t>{VALUE});
    }

} // namespace
} // namespace quadrille::datalink
