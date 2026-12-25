#pragma once

#include "sim/constants/step_link.hpp"
#include "sim/models/step_answer.hpp"
#include "sim/models/step_frame.hpp"
#include "sim/models/step_hello.hpp"
#include "sim/services/abs_step_transport.hpp"
#include "sim/services/step_channel.hpp"
#include "sim/types/step_frame_kind.hpp"

#include <chrono>
#include <cstdint>
#include <memory>
#include <vector>

namespace quadrille::sim
{

/**
 * @brief The end of Gazebo of the link of a step: who has joined, the wait for its answers, its
 *        limit, who has left. One drone at most
 * @note No lock: the calls must never overlap.
 */
class StepServer final
{
  public:
    /** @brief What a wait for the answer of a frame gave */
    enum class Wait : std::uint8_t
    {
        NOTHING,  ///< No drone, or no frame since the last call
        ANSWERED, ///< The answer of the last frame is read
        LEFT,     ///< The drone left, or sent what is not the answer awaited: the link has ended
        TOO_LATE  ///< No answer came in time: the link has ended
    };

    /**
     * @brief Make the end of Gazebo
     * @param transport Where the drones connect, which listens already; none joins when it does not
     * @param answerTimeout The longest to wait for an answer, or for the hello of a drone that
     *        connects, in real time
     */
    explicit StepServer(std::unique_ptr<AbsStepTransport> transport,
                        std::chrono::nanoseconds answerTimeout = ANSWER_TIMEOUT);

    /**
     * @brief Wait for the answer of the last frame, before the physics of a step. A drone that left
     *        while no frame waits is seen too, without waiting
     * @note LEFT speaks of the drone before when a new one joined since a send found it gone.
     * @param answer Set to the answer when the result is ANSWERED; left as it is otherwise
     * @return What the wait gave; LEFT and TOO_LATE are given once
     */
    [[nodiscard]] Wait waitForAnswer(StepAnswer &answer);

    /**
     * @brief Answer a drone that asks to join, without waiting; to be called at each step, paused
     *        or not. It takes one new visitor, and hears every visitor that has not said its hello,
     *        in the order they came: a silent one holds back no other
     * @param time The simulated time
     * @param step The length of a step of the physics
     */
    void greet(std::chrono::nanoseconds time, std::chrono::nanoseconds step);

    /**
     * @brief Send a frame to the drone that has joined, if any, after the physics of a step
     * @param frame The sensors of the step; its kind, number and waitedNs are set here
     */
    void sendStep(StepFrame frame);

    /**
     * @brief Tell the drone why the link ends, then end it; nothing when there is no drone
     * @param reason Why the link ends
     */
    void end(StepFrameKind reason);

    /**
     * @brief Tell whether a drone has joined
     * @return true when one has, and the link with it has not ended
     */
    [[nodiscard]] bool hasDrone() const;

  private:
    /** @brief A drone connected, its hello awaited */
    struct Visitor
    {
        std::unique_ptr<StepChannel> channel;        ///< Null once the drone has joined
        std::chrono::steady_clock::time_point since; ///< When it was taken
    };

    /** @brief What became of a visitor that is heard */
    enum class HearResult : std::uint8_t
    {
        OK,     ///< Its hello is answered: it joined, or is refused
        SILENT, ///< Its hello may still come
        LOST    ///< Its hello never will: it left, was too long to say it, or said something else
    };

    /** @brief Take one new visitor, when one connects */
    void takeVisitor();

    /**
     * @brief Read the hello of a visitor, without waiting, and answer it
     * @param visitor The visitor; its channel is moved out when it joins
     * @param time The simulated time
     * @param step The length of a step of the physics
     * @return SILENT when the visitor is to be heard again; otherwise, it is done with
     */
    [[nodiscard]] HearResult hear(Visitor &visitor,
                                  std::chrono::nanoseconds time,
                                  std::chrono::nanoseconds step);

    /**
     * @brief Answer the hello of a visitor, which joins when it is welcome
     * @param visitor The visitor; its channel is moved out when it joins
     * @param hello What it said
     * @param time The simulated time
     * @param step The length of a step of the physics
     */
    void welcome(Visitor &visitor,
                 const StepHello &hello,
                 std::chrono::nanoseconds time,
                 std::chrono::nanoseconds step);

    /** @brief See, without waiting, whether the drone left while no frame waits */
    [[nodiscard]] Wait checkDrone();

    const std::unique_ptr<AbsStepTransport> m_transport;
    const std::chrono::nanoseconds m_answerTimeout;

    std::vector<Visitor> m_visitors;      ///< In the order they came
    std::unique_ptr<StepChannel> m_drone; ///< Null when no drone has joined
    std::uint64_t m_number{0};            ///< Of the last frame sent to the drone
    bool m_awaited{false};                ///< The last frame waits for its answer
    bool m_leftUntold{false};             ///< A send found the drone gone
    std::chrono::nanoseconds m_waited{0}; ///< For the answer of the frame before
};

} // namespace quadrille::sim
