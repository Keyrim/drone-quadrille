#include "capture_log_sink.hpp"
#include "manual_clock_driver.hpp"
#include "memory_link.hpp"

#include "datalink/constants/datalink_constants.hpp"
#include "datalink/constants/link_timings.hpp"
#include "datalink/models/datalink_buffers.hpp"
#include "datalink/models/link_config.hpp"
#include "datalink/models/node_identity.hpp"
#include "datalink/models/service_claim.hpp"
#include "datalink/models/service_link.hpp"
#include "datalink/services/abs_datalink_service.hpp"
#include "datalink/services/datalink_manager.hpp"
#include "datalink/types/datalink_wake_up.hpp"
#include "datalink/types/node_id.hpp"
#include "datalink/types/node_type.hpp"
#include "diag/services/diag_manager.hpp"
#include "time/services/time_manager.hpp"
#include "time/types/clocks.hpp"

#include <act_ao/active_object.hpp>
#include <act_os/clock.hpp>
#include <act_timer/timer_manager.hpp>

#include <gtest/gtest.h>

#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <thread>

namespace quadrille::datalink
{
namespace
{

    using std::chrono_literals::operator""ms;
    using std::chrono_literals::operator""s;

    /** @brief How long the thread runs before it is stopped */
    constexpr auto RUN = 50ms;
    /** @brief The longest wait for the turns of the tick */
    constexpr auto TICK_WAIT = 2s;
    /** @brief The turns that tell the tick runs: the first, asked by init(), then one of the
     *         tick */
    constexpr std::size_t TICK_TURNS = 2;
    constexpr NodeId NODE_ID = 0xD1; ///< The identity of the node

    /** @brief A service that counts the turns, read by the thread of the test */
    class TurnCounter final : public AbsDatalinkService
    {
      public:
        /** @brief Links the counter in the manager, which must outlive it */
        explicit TurnCounter(DatalinkManager &manager)
            : m_manager(manager),
              m_link{.service = this,
                     .claim = {.kind = ServiceKind::RELIABLE_SENDER, .messageId = 0}}
        {
            static_cast<void>(manager.linkService(m_link));
        }

        /** @brief Unlinks the counter */
        ~TurnCounter()
        {
            m_manager.unlinkService(m_link);
        }

        TurnCounter(const TurnCounter &) = delete;
        TurnCounter(TurnCounter &&) = delete;
        TurnCounter &operator=(const TurnCounter &) = delete;
        TurnCounter &operator=(TurnCounter &&) = delete;

        [[nodiscard]] bool onMessage(NodeId /*source*/,
                                     std::uint32_t /*messageId*/,
                                     std::span<const std::uint8_t> /*payload*/,
                                     act::os::Clock::time_point /*now*/) override
        {
            return false;
        }

        void onNodeAppeared(NodeId /*node*/, NodeType /*type*/) override
        {
        }

        void onNodeLost(NodeId /*node*/, NodeType /*type*/) override
        {
        }

        void onNodeForgotten(NodeId /*node*/) override
        {
        }

        void process(act::os::Clock::time_point /*now*/) override
        {
            turns.fetch_add(1);
        }

        std::atomic<std::size_t> turns{0}; ///< The turns run

      private:
        DatalinkManager &m_manager;
        ServiceLink m_link;
    };

    TEST(DatalinkThreads, StopsWhileTheTickRuns)
    {
        time::ManualClockDriver logSystem;
        time::ManualClockDriver logLogical;
        time::TimeManager logTime{logSystem, logLogical};
        diag::CaptureLogSink sink;
        diag::DiagManager diag{logTime, sink};
        ASSERT_TRUE(logTime.init());
        ASSERT_TRUE(diag.init());
        act::timer::TimerManager timers;
        timers.start({.name = "timers"});
        MemoryLink link{1};
        const std::array<LinkConfig, 1> configs{{{.link = &link, .timing = UART_TIMING}}};
        DatalinkBuffers<1, 2, 2, MAX_IN_FLIGHT_PER_NEIGHBOUR> buffers;

        {
            // As in a program: the object before the manager, started once init() succeeded.
            act::ao::ActiveObject<DatalinkWakeUp, DatalinkManager::QUEUE_CAPACITY> thread;
            std::optional<DatalinkManager> manager;
            manager.emplace(
                time::Clocks{.system = timers, .logical = timers},
                logTime,
                diag,
                thread,
                configs,
                NodeIdentity{.id = NODE_ID, .type = NodeType::FLIGHT_CONTROLLER, .start = 1},
                buffers.storage());
            ASSERT_TRUE(manager->init());
            std::optional<TurnCounter> counter;
            counter.emplace(*manager);
            thread.start(*manager, {.name = "datalink"});

            std::this_thread::sleep_for(RUN);
            const auto deadline = std::chrono::steady_clock::now() + TICK_WAIT;
            while (counter->turns.load() < TICK_TURNS &&
                   std::chrono::steady_clock::now() < deadline)
            {
                std::this_thread::sleep_for(TICK_PERIOD);
            }
            EXPECT_GE(counter->turns.load(), TICK_TURNS);

            manager->stop();
            thread.stop();
            // The tick is stopped: at most the call it was in posts, refused once the object ended.
            std::this_thread::sleep_for(3 * TICK_PERIOD);
            EXPECT_LE(thread.refusedCount(), 1U);
            counter.reset();
            manager.reset();
        }
        timers.stop();
    }

} // namespace
} // namespace quadrille::datalink
