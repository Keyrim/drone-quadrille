#pragma once

#include "datalink/models/transport_counters.hpp"
#include "datalink/services/abs_link.hpp"
#include "datalink/types/neighbour.hpp"
#include "diag/services/logger.hpp"

#include <atomic>
#include <cstdint>
#include <mutex>
#include <optional>
#include <span>
#include <thread>

namespace quadrille::diag
{
class DiagManager;
}

namespace quadrille::datalink
{

class AbsLinkListener;

/**
 * @brief A link over UDP on the laptop: one datagram is one frame, the neighbour is the IPv4
 *        address and the port of its sender
 * @note Binds every address of the laptop. Receives in a thread of its own, which drops a
 *       datagram longer than a frame, and logs it once per second at most, whatever else arrives.
 *       Logs as `udp`.
 */
class UdpLink : public AbsLink
{
  public:
    /**
     * @brief Constructor; nothing is opened
     * @param diag The logs; must outlive the link
     * @param localPort The port to bind; 0 for a port the OS picks
     * @param broadcastTo The neighbour broadcast() sends to; none for a link that broadcasts
     *        nothing
     */
    UdpLink(diag::DiagManager &diag, std::uint16_t localPort, std::optional<Neighbour> broadcastTo);

    /**
     * @brief Destructor; stops the link
     * @note Never called from a call made by the thread of the link.
     */
    ~UdpLink() override;

    UdpLink(const UdpLink &) = delete;
    UdpLink(UdpLink &&) = delete;
    UdpLink &operator=(const UdpLink &) = delete;
    UdpLink &operator=(UdpLink &&) = delete;

  public:
    /**
     * @brief Get the neighbour of an address and a port
     * @param ipv4 The IPv4 address, in host order
     * @param port The UDP port, in host order
     * @return The neighbour: `(ipv4 << 16) | port`
     */
    [[nodiscard]] static Neighbour NeighbourOf(std::uint32_t ipv4, std::uint16_t port);

    /**
     * @brief Get the port bound
     * @return The port, in host order; 0 until the link is started
     */
    [[nodiscard]] std::uint16_t localPort() const;

  public:
    /** @brief Open the socket, bind it, and make the thread that receives */
    [[nodiscard]] StartResult start(AbsLinkListener &listener) override;

    /** @brief Stop the thread, then close the socket; a send() after it fails */
    void stop() override;

    /**
     * @brief Send a frame in a datagram, without waiting
     * @note May be called after stop() returned: it then returns FAILED.
     * @return OK when the system took the datagram; FAILED when the link is not started, the
     *         frame is longer than BLOCK_SIZE, or the system refused it, logged once per run of
     *         failures
     */
    [[nodiscard]] SendResult send(Neighbour to, std::span<const std::uint8_t> frame) override;

    /**
     * @brief Send a frame to the neighbour given to the constructor, as send() does
     * @return OK when no neighbour was given: the frame reaches none, as a broadcast heard by none
     */
    [[nodiscard]] SendResult broadcast(std::span<const std::uint8_t> frame) override;

    /**
     * @brief Get what the link dropped before it gave a frame
     * @note A datagram has no framing of its own: only droppedOversize counts, a datagram longer
     *       than BLOCK_SIZE. Callable from any thread.
     * @return The counts since start()
     */
    [[nodiscard]] TransportCounters counters() const override;

  private:
    /** @brief The loop of the thread: receives the datagrams, gives the frames to the listener */
    void run(int socket, AbsLinkListener &listener);

  private:
    diag::Logger m_logger;
    const std::uint16_t m_requestedPort;
    const std::optional<Neighbour> m_broadcastTo;
    mutable std::mutex m_mutex; ///< Guards m_socket and m_port; never held while logging
    int m_socket{-1};           ///< The socket, or -1 when the link is not started
    std::uint16_t m_port{0};    ///< The port bound
    std::atomic<bool> m_stopping{false};
    std::atomic<bool> m_sendFailing{false};          ///< The last send failed: the run is logged
    std::atomic<std::uint32_t> m_droppedOversize{0}; ///< The datagrams longer than a block
    std::thread m_thread;
};

} // namespace quadrille::datalink
