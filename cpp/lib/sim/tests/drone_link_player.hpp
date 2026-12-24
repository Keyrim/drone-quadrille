#pragma once

#include "sim/constants/sim_timings.hpp"
#include "sim/constants/step_link.hpp"
#include "sim/models/sim_config.hpp"
#include "sim/models/step_answer.hpp"
#include "sim/models/step_frame.hpp"
#include "sim/services/abs_step_transport.hpp"
#include "sim/services/sim_manager.hpp"
#include "sim/services/step_server.hpp"
#include "sim/services/udp_step_transport.hpp"
#include "sim/services/unix_step_transport.hpp"
#include "sim/types/step_frame_kind.hpp"
#include "sim/types/step_transport_kind.hpp"
#include "sim/utilities/step_socket_name.hpp"

#include <gtest/gtest.h>

#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <future>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace quadrille::sim
{

/**
 * @brief The test in the place of the plugin of Gazebo: the other end of the link of a drone, whose
 *        steps the test makes one at a time
 * @note It has a drone or a port of its own, out of the way of a running Gazebo and of the tests
 *       run at the same time. Its calls must never overlap, as those of StepServer.
 */
class DroneLinkPlayer
{
  public:
    /** @brief What the accelerometer of a drone at rest measures along Z, in m/s² */
    static constexpr float GRAVITY = 9.8F;

    /** @return The name of a drone that no other test has */
    static std::string NewDrone()
    {
        static std::atomic<int> COUNT{0};
        return "test-" + std::to_string(::getpid()) + "-" + std::to_string(++COUNT);
    }

    /**
     * @brief Listen for the program of a drone, from now on
     * @param transport How it joins; over UDP, on a port that the system picks
     * @param drone The name of the drone
     */
    explicit DroneLinkPlayer(StepTransportKind transport = StepTransportKind::UNIX,
                             std::string drone = NewDrone())
        : m_config{.drone = std::move(drone), .transport = transport},
          m_server(listen())
    {
    }

    /**
     * @brief Get what makes a manager join this player
     * @param maxRotorSpeed The highest speed of a rotor, in rad/s
     * @return The configuration of the manager
     */
    [[nodiscard]] SimConfig config(double maxRotorSpeed = 0.0) const
    {
        SimConfig config = m_config;
        config.maxRotorSpeed = maxRotorSpeed;
        return config;
    }

    /**
     * @brief Greet the drones, as Gazebo does at each step, until an init() returns
     * @param init The init() of a manager, which runs in another thread
     * @param time The simulated time
     * @param step The length of a step of the physics
     * @return What init() returned
     */
    [[nodiscard]] bool greetUntil(std::future<bool> init,
                                  std::chrono::nanoseconds time,
                                  std::chrono::nanoseconds step = IMU_PERIOD)
    {
        while (init.wait_for(GREET_PERIOD) != std::future_status::ready)
        {
            m_server.greet(time, step);
        }
        return init.get();
    }

    /**
     * @brief Run the init() of a manager, greeted as Gazebo does
     * @param sim The manager
     * @param time The simulated time
     * @param step The length of a step of the physics
     * @return What init() returned
     */
    [[nodiscard]] bool join(SimManager &sim,
                            std::chrono::nanoseconds time,
                            std::chrono::nanoseconds step = IMU_PERIOD)
    {
        return greetUntil(std::async(std::launch::async, [&sim] { return sim.init(); }),
                          time,
                          step);
    }

    /** @return The measures of a drone at rest, with no new field nor pressure */
    static StepFrame AtRest()
    {
        return {.acceleration = {0.0F, 0.0F, GRAVITY}};
    }

    /**
     * @brief Send the frame of a step, without waiting for its answer
     * @param time The simulated time of the step
     * @param measures Its measures; what else is in the frame is set here
     */
    void send(std::chrono::nanoseconds time, StepFrame measures = AtRest())
    {
        measures.timeNs = time.count();
        m_server.sendStep(measures);
    }

    /** @return The answer of the last frame, waited for; none when the drone left, or did not
     *          answer in time */
    [[nodiscard]] std::optional<StepAnswer> answer()
    {
        StepAnswer answer;
        return m_server.waitForAnswer(answer) == StepServer::Wait::ANSWERED ? std::optional{answer}
                                                                            : std::nullopt;
    }

    /**
     * @brief Make a step: send its frame, and wait for the answer
     * @param time The simulated time of the step
     * @param measures Its measures
     * @return The answer; none when the drone left, or did not answer in time
     */
    [[nodiscard]] std::optional<StepAnswer> step(std::chrono::nanoseconds time,
                                                 const StepFrame &measures = AtRest())
    {
        send(time, measures);
        return answer();
    }

    /** @brief End the link, with its reason */
    void end(StepFrameKind reason)
    {
        m_server.end(reason);
    }

    /** @return Whether the program of the drone has joined, and has not left */
    [[nodiscard]] bool hasDrone() const
    {
        return m_server.hasDrone();
    }

  private:
    /** @brief The time between two greetings */
    static constexpr std::chrono::microseconds GREET_PERIOD{100};

    /** @brief Make the transport of the configuration, which listens, its port then known */
    std::vector<std::unique_ptr<AbsStepTransport>> listen()
    {
        std::vector<std::unique_ptr<AbsStepTransport>> transports;
        if (m_config.transport == StepTransportKind::UDP)
        {
            auto udp = std::make_unique<UdpStepTransport>(std::uint16_t{0});
            EXPECT_EQ(udp->listen(), AbsStepTransport::ListenResult::OK);
            m_config.udpPort = udp->port();
            transports.push_back(std::move(udp));
        }
        else
        {
            transports.push_back(
                std::make_unique<UnixStepTransport>(stepSocketNameOf(m_config.drone)));
            EXPECT_EQ(transports.back()->listen(), AbsStepTransport::ListenResult::OK);
        }
        return transports;
    }

    SimConfig m_config; ///< Before the server, whose transport is made from it
    StepServer m_server;
};

} // namespace quadrille::sim
