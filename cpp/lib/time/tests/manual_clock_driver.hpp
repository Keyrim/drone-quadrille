#pragma once

#include "time/services/abs_clock_driver.hpp"
#include "time/services/abs_wake_up_listener.hpp"
#include "time/types/clocks.hpp"

#include <optional>

namespace quadrille::time
{

/**
 * @brief A clock driver for the tests: its time moves only when the test moves it, and the
 *        calls are made in the thread of the test
 */
class ManualClockDriver : public AbsClockDriver
{
  public:
    [[nodiscard]] bool start(AbsWakeUpListener &listener) override
    {
        m_listener = &listener;
        return true;
    }

    [[nodiscard]] Duration now() const override
    {
        return m_now;
    }

    void wakeUpAt(std::optional<Duration> deadline) override
    {
        m_deadline = deadline;
    }

    void lock() override
    {
    }

    void unlock() override
    {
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

  private:
    AbsWakeUpListener *m_listener{nullptr};
    Duration m_now{};
    std::optional<Duration> m_deadline;
};

} // namespace quadrille::time
