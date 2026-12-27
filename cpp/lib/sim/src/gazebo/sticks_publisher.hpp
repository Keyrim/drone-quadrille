#pragma once

#include "sim/models/sticks.hpp"
#include "sim/types/sticks_state.hpp"

#include <gz/transport/Node.hh>

#include <chrono>
#include <cstdint>
#include <optional>
#include <string>

namespace quadrille::sim
{

/**
 * @brief Publishes the sticks of the pilot of a drone, for the window of Gazebo
 * @note The rate is one of real time: what is shown goes on when the world is paused, or slow.
 */
class SticksPublisher final
{
  public:
    /** @brief The real time between two messages of the same state */
    static constexpr std::chrono::milliseconds PERIOD{50};

    /** @brief The outcome of start() */
    enum class StartResult : std::uint8_t
    {
        OK,     ///< What is offered is published
        REFUSED ///< Gazebo refused the topic: nothing is published
    };

    /**
     * @brief Announce the topic, /<drone>/sticks; the reason of a failure is logged
     * @param drone The name of the drone
     * @return OK when the topic is announced
     */
    [[nodiscard]] StartResult start(const std::string &drone);

    /**
     * @brief Publish the sticks at once when their state is a new one, else when PERIOD has passed
     *        since the last message; nothing when start() failed
     * @param sticks The sticks
     * @param time The simulated time, the stamp of the message
     */
    void offer(const Sticks &sticks, std::chrono::nanoseconds time);

  private:
    std::string m_name;                                    ///< The topic, for the log
    std::optional<gz::transport::Node> m_node;             ///< None before start()
    std::optional<gz::transport::Node::Publisher> m_topic; ///< None unless start() succeeded
    std::optional<SticksState> m_state;                    ///< The last published; none at first
    std::chrono::steady_clock::time_point m_last;          ///< When it was, in real time
};

} // namespace quadrille::sim
