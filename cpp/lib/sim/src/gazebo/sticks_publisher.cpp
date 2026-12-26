#include "gazebo/sticks_publisher.hpp"

#include "gazebo/sticks_message.hpp"
#include "sim/models/sticks.hpp"

#include <gz/common/Console.hh>
#include <gz/msgs/joy.pb.h>
#include <gz/transport/Node.hh>

#include <chrono>
#include <exception>
#include <string>

namespace quadrille::sim
{

SticksPublisher::StartResult SticksPublisher::start(const std::string &drone)
{
    m_name = "/" + drone + "/sticks";
    // gz-transport may throw, from the making of the node on (CPP-5): turned into a refusal.
    try
    {
        m_node.emplace();
        gz::transport::Node::Publisher topic = m_node->Advertise<gz::msgs::Joy>(m_name);
        if (!topic)
        {
            gzerr << "The sticks of the pilot are not shown: the topic [" << m_name
                  << "] is refused" << '\n';
            return StartResult::REFUSED;
        }
        m_topic = topic;
    }
    catch (const std::exception &error)
    {
        gzerr << "The sticks of the pilot are not shown: [" << m_name << "]: " << error.what()
              << '\n';
        return StartResult::REFUSED;
    }
    return StartResult::OK;
}

void SticksPublisher::offer(const Sticks &sticks, std::chrono::nanoseconds time)
{
    const auto now = std::chrono::steady_clock::now();
    if (!m_topic || (m_state == sticks.state && now - m_last < PERIOD))
    {
        return;
    }
    m_state = sticks.state;
    m_last = now;
    // gz-transport may throw (CPP-5): the message is lost.
    try
    {
        m_topic->Publish(messageOf(sticks, time));
    }
    catch (const std::exception &error)
    {
        gzerr << "[" << m_name << "]: a message is lost, " << error.what() << '\n';
    }
}

} // namespace quadrille::sim
