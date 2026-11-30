#pragma once

#include "time/services/abs_clock_driver.hpp"
#include "time/services/abs_wake_up_listener.hpp"
#include "time/types/clocks.hpp"

#include <gtest/gtest.h>

#include <optional>

namespace quadrille::time
{

/**
 * @brief A clock driver for the tests: its time moves only when the test moves it, and the
 *        calls are made in the thread of the test
 * @note Its lock checks how it is used: taken again while held, which would deadlock with a
 *       real mutex, or a deadline given without it, fails the test.
 */
class ManualClockDriver : public AbsClockDriver
{
  public:
    [[nodiscard]] StartResult start(AbsWakeUpListener &listener) override
    {
        m_listener = &listener;
        return StartResult::OK;
    }

    void stop() override
    {
        m_listener = nullptr;
    }

    [[nodiscard]] Duration now() const override
    {
        return m_now;
    }

    void wakeUpAt(std::optional<Duration> deadline) override
    {
        EXPECT_EQ(m_lockDepth, 1) << "a deadline is given with the lock held";
        m_deadline = deadline;
    }

    void lock() override
    {
        EXPECT_EQ(m_lockDepth, 0) << "the lock is taken again while held: a deadlock";
        ++m_lockDepth;
    }

    void unlock() override
    {
        EXPECT_EQ(m_lockDepth, 1) << "the lock is released while not held";
        --m_lockDepth;
    }

    /**
     * @brief Move the time forward, then wake up the listener if a deadline is reached
     * @param step How far the time moves
     */
    void advance(Duration step)
    {
        m_now += step;
        if (m_listener != nullptr && m_deadline.has_value() && *m_deadline <= m_now)
        {
            m_listener->onWakeUp();
        }
    }

    /**
     * @brief Get the deadline last given by the clock service
     * @return The deadline, or none
     */
    [[nodiscard]] std::optional<Duration> deadline() const
    {
        return m_deadline;
    }

    /**
     * @brief Test if the listener is still called
     * @return True between start() and stop()
     */
    [[nodiscard]] bool isStarted() const
    {
        return m_listener != nullptr;
    }

  private:
    AbsWakeUpListener *m_listener{nullptr};
    Duration m_now{};
    std::optional<Duration> m_deadline;
    int m_lockDepth{0};
};

} // namespace quadrille::time
