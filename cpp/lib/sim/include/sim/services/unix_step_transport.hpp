#pragma once

#include "sim/services/abs_step_transport.hpp"

#include <memory>
#include <string>

namespace quadrille::sim
{

/** @brief The link of a step over a Unix socket, SOCK_SEQPACKET, by a name of the abstract
 *         namespace: a crash leaves no file */
class UnixStepTransport final : public AbsStepTransport
{
  public:
    /**
     * @brief Make the transport of a name
     * @param name The name of the socket; one too long for the system makes listen() and connect()
     *        fail
     */
    explicit UnixStepTransport(std::string name);

    /** @brief Close the listener */
    ~UnixStepTransport() override;

    UnixStepTransport(const UnixStepTransport &) = delete;
    UnixStepTransport &operator=(const UnixStepTransport &) = delete;
    UnixStepTransport(UnixStepTransport &&) = delete;
    UnixStepTransport &operator=(UnixStepTransport &&) = delete;

    [[nodiscard]] ListenResult listen() override;
    [[nodiscard]] std::unique_ptr<StepChannel> accept() override;
    [[nodiscard]] ConnectResult connect(std::unique_ptr<StepChannel> &channel) override;

  private:
    const std::string m_name;
    int m_listener{-1}; ///< -1 before listen()
};

} // namespace quadrille::sim
