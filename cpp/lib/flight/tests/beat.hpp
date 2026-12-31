#pragma once

#include <atomic>
#include <cstdint>
#include <functional>
#include <stop_token>
#include <thread>
#include <utility>

namespace quadrille::flight
{

/** @brief A thread that does the same thing again and again, and never gives its processor up:
 *         the others would meet it too rarely */
class Beat
{
  public:
    /** @brief Start it
     *  @param turn What it does */
    explicit Beat(std::function<void()> turn)
        : m_turn(std::move(turn)),
          m_thread([this](const std::stop_token &stopToken) { run(stopToken); })
    {
    }

    /** @brief Wait for a turn that begins after the call: the one that runs may have begun
     *         before */
    void waitForAWholeTurn() const
    {
        const std::uint32_t before = m_turns.load();
        while (m_turns.load() - before < 2)
        {
            std::this_thread::yield();
        }
    }

    /** @brief Stop it; what it did can then be read */
    void stop()
    {
        m_thread.request_stop();
        m_thread.join();
    }

  private:
    void run(const std::stop_token &stopToken)
    {
        while (!stopToken.stop_requested())
        {
            m_turn();
            m_turns.fetch_add(1);
        }
    }

    std::function<void()> m_turn;
    std::atomic<std::uint32_t> m_turns{0};
    std::jthread m_thread; ///< Last: it uses the two above
};

} // namespace quadrille::flight
