#include "board_scenario.hpp"

#include "datalink/services/datalink_manager.hpp"
#include "datalink/types/datalink_wake_up.hpp"
#include "diag/linux/stdout_log_sink.hpp"
#include "diag/services/diag_manager.hpp"
#include "time/services/time_manager.hpp"
#include "time/types/clocks.hpp"

#include <act_ao/active_object.hpp>
#include <act_timer/timer_manager.hpp>

#include <gtest/gtest.h>

#include <chrono>
#include <cstdint>
#include <iostream>
#include <memory>
#include <thread>

namespace quadrille::datalink
{
namespace
{

    /** @brief The thread of a node of the scenario */
    using Thread = act::ao::ActiveObject<DatalinkWakeUp, DatalinkManager::QUEUE_CAPACITY>;

    /** @brief Waits in the thread of the test */
    void sleepMs(std::uint32_t milliseconds)
    {
        std::this_thread::sleep_for(std::chrono::milliseconds(milliseconds));
    }

    // The scenario of the checks on the boards, on the threads of the laptop: the counts expected
    // are those of the boards (tests/stm32f405/check.gdb, tests/esp32c3/datalink_check.cpp).
    TEST(BoardScenario, PassesOnTheLaptop)
    {
        // Made before diag and the scenario, so they outlive them.
        act::timer::TimerManager timers;
        timers.start({.name = "timers"});
        const time::Clocks clocks{.system = timers, .logical = timers};
        time::TimeManager time;
        ASSERT_TRUE(time.init());
        diag::StdoutLogSink sink;
        diag::DiagManager diag{clocks, time, sink};
        ASSERT_TRUE(diag.init());
        Thread drone;
        Thread gateway;
        Thread ground;
        // On the heap: the memory of three nodes is too large for the stack of a test.
        const auto scenario =
            std::make_unique<BoardScenario>(clocks, time, diag, drone, gateway, ground);
        BoardScenarioResults results{};

        ASSERT_TRUE(scenario->start());
        drone.start(scenario->drone(), {.name = "drone"});
        gateway.start(scenario->gateway(), {.name = "gateway"});
        ground.start(scenario->ground(), {.name = "ground"});
        scenario->run(&sleepMs, results);
        scenario->stop();
        drone.stop();
        gateway.stop();
        ground.stop();

        EXPECT_EQ(results.done, 1U);
        EXPECT_EQ(results.groundReceived, BoardScenario::RELIABLE_MESSAGES);
        EXPECT_EQ(results.groundDuplicates, 0U);
        EXPECT_EQ(results.ackedReceived, BoardScenario::ACKED_MESSAGES);
        EXPECT_EQ(results.ackedDuplicates, 0U);
        EXPECT_EQ(results.refusedFull, 0U);
        EXPECT_GE(results.logReceived, 1U);
        // The hop to the ground went down, longer than the drone takes to lose the ground.
        EXPECT_GE(results.backendLost, 1U);
        std::cout << "board scenario: groundReceived " << results.groundReceived
                  << ", groundDuplicates " << results.groundDuplicates << ", ackedReceived "
                  << results.ackedReceived << ", ackedDuplicates " << results.ackedDuplicates
                  << ", refusedFull " << results.refusedFull << ", logReceived "
                  << results.logReceived << ", backendLost " << results.backendLost
                  << ", relayDropped " << results.relayDropped << ", drainMs " << results.drainMs
                  << '\n';
    }

} // namespace
} // namespace quadrille::datalink
