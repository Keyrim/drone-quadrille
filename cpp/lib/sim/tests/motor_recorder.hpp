#pragma once

#include <gz/msgs/actuators.pb.h>
#include <gz/msgs/empty.pb.h>
#include <gz/transport/Node.hh>

#include <chrono>
#include <condition_variable>
#include <mutex>
#include <string>
#include <vector>

namespace quadrille::sim
{

/**
 * @brief The test in the place of the rotors of Gazebo: keeps the messages of a topic of speeds, in
 *        order
 * @note gz-transport handles the messages published in one process in one thread, in their order:
 *       settle() rests on it, so that a test knows that nothing more comes without waiting for it.
 * @warning Call settle() after the last message, before the recorder is destroyed: gz-transport
 *          does not wait for the message that it hands over.
 */
class MotorRecorder
{
  public:
    using Speeds = std::vector<double>; ///< The speeds of a message, in rad/s, in its order

    /**
     * @brief Start to listen
     * @param topic The topic of the speeds
     */
    explicit MotorRecorder(const std::string &topic)
        : m_marks(m_node.Advertise<gz::msgs::Empty>(topic + "/mark")),
          m_isListening(m_node.Subscribe(topic, &MotorRecorder::onSpeeds, this) &&
                        m_node.Subscribe(topic + "/mark", &MotorRecorder::onMark, this))
    {
    }

    /**
     * @brief Wait until every message published so far is handled, and what the handling of them
     *        published is heard
     * @return false when it does not listen, or after a few seconds
     */
    [[nodiscard]] bool settle()
    {
        // Behind the first mark, what was published before is handled; behind the second one, what
        // it published in turn.
        return m_isListening && passMark() && passMark();
    }

    /** @return What was heard so far */
    [[nodiscard]] std::vector<Speeds> heard() const
    {
        const std::scoped_lock guard{m_mutex};
        return m_heard;
    }

  private:
    /** @brief How long a mark may take to come, in real time */
    static constexpr std::chrono::seconds MARK_TIMEOUT{5};

    /** @brief Publish a mark, and wait until it comes */
    [[nodiscard]] bool passMark()
    {
        std::unique_lock guard{m_mutex};
        const int next = m_marksHeard + 1;
        m_marks.Publish(gz::msgs::Empty{});
        return m_marked.wait_for(guard, MARK_TIMEOUT, [this, next] {
            return m_marksHeard == next;
        });
    }

    /** @brief A message of the speeds, from the thread of gz-transport */
    void onSpeeds(const gz::msgs::Actuators &speeds)
    {
        const std::scoped_lock guard{m_mutex};
        m_heard.emplace_back(speeds.velocity().begin(), speeds.velocity().end());
    }

    /** @brief A mark, from the thread of gz-transport */
    void onMark(const gz::msgs::Empty & /*mark*/)
    {
        const std::scoped_lock guard{m_mutex};
        ++m_marksHeard;
        m_marked.notify_all();
    }

    mutable std::mutex m_mutex; ///< Held by each access to the two below
    std::vector<Speeds> m_heard;
    int m_marksHeard{0};
    std::condition_variable m_marked; ///< Told at each mark
    gz::transport::Node m_node;
    gz::transport::Node::Publisher m_marks;
    bool m_isListening;
};

} // namespace quadrille::sim
