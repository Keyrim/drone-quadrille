#pragma once

#include "baro/services/abs_baro_driver.hpp"
#include "baro/services/abs_baro_driver_listener.hpp"

namespace quadrille::baro
{

/**
 * @brief A driver of baro for the tests: the task is the thread of the test, which runs the calls
 *        asked when it says
 */
class ManualBaroDriver : public AbsBaroDriver
{
  public:
    [[nodiscard]] StartResult start(AbsBaroDriverListener &listener) override
    {
        if (startResult == StartResult::OK)
        {
            m_listener = &listener;
        }
        return startResult;
    }

    void wakeUp() override
    {
        m_pending = true;
    }

    void wakeUpFromInterrupt() override
    {
        m_pending = true;
    }

    /** @brief Call the listener while a wake-up is pending: one asked during a call makes one more
     */
    void runPending()
    {
        while (m_listener != nullptr && m_pending)
        {
            m_pending = false;
            m_listener->onWakeUp();
        }
    }

    StartResult startResult{StartResult::OK}; ///< What start() returns

  private:
    AbsBaroDriverListener *m_listener{nullptr};
    bool m_pending{false};
};

} // namespace quadrille::baro
