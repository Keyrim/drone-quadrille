#pragma once

#include "datalink/models/transport_counters.hpp"
#include "datalink/services/abs_link.hpp"
#include "datalink/types/neighbour.hpp"
#include "diag/services/logger.hpp"

#include <atomic>
#include <chrono>
#include <cstdint>
#include <mutex>
#include <optional>
#include <span>
#include <thread>
#include <vector>

namespace quadrille::diag
{
class DiagManager;
}

namespace quadrille::datalink
{

class AbsLinkListener;

/**
 * @brief A link over UDP on the laptop: one datagram is one block, the neighbour is the IPv4
 *        address and the port of the data of its sender
 * @note Two sockets, on every address of the laptop. The socket of the discovery is bound to the
 *       port of the discovery, shared by every link of the laptop (SO_REUSEADDR), and only
 *       receives: each link gets every broadcast. The socket of the data is bound to a port the
 *       system picks; it sends every block and every broadcast, and receives the blocks sent to
 *       this link. A block is never sent to the port of the discovery, which one socket of the
 *       laptop only would get.
 * @note A datagram from an address of the laptop is named as from 127.0.0.1, with its port: two
 *       links of the laptop name each other the same whatever interface a datagram took, and a
 *       link heard by every interface is one neighbour.
 * @note Receives in a thread of its own, which waits on both sockets; it drops a datagram longer
 *       than a block, and logs it once per second at most, whatever else arrives. Logs as `udp`.
 */
class UdpLink : public AbsLink
{
  public:
    /**
     * @brief Constructor; nothing is opened
     * @param diag The logs; must outlive the link
     * @param discoveryPort The port of the discovery, that every node of the network binds and
     *        broadcasts to
     */
    UdpLink(diag::DiagManager &diag, std::uint16_t discoveryPort);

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
     * @brief Get the port of the socket of the data, which the neighbours send to
     * @return The port, in host order; 0 until the link is started
     */
    [[nodiscard]] std::uint16_t dataPort() const;

  public:
    /**
     * @brief Open both sockets, bind them, read the addresses of the laptop, and make the thread
     *        that receives
     * @return OK, or already started; NO_SOCKET when a socket could not be opened or bound, the
     *         port of the discovery held by a socket that does not share it for instance;
     *         NO_CONTEXT when the thread could not be made. Each failure is logged.
     */
    [[nodiscard]] StartResult start(AbsLinkListener &listener) override;

    /** @brief Stop the thread, then close both sockets; a send after it fails */
    void stop() override;

    /**
     * @brief Send a block in a datagram from the socket of the data, without waiting
     * @note May be called after stop() returned: it then returns FAILED.
     * @return OK when the system took the datagram; FAILED when the link is not started, the
     *         block is longer than BLOCK_SIZE, or the system refused it, logged once per run of
     *         failures
     */
    [[nodiscard]] SendResult send(Neighbour to, std::span<const std::uint8_t> block) override;

    /**
     * @brief Send a block, from the socket of the data, to the port of the discovery at the
     *        broadcast address of each IPv4 interface up that has one, and at 127.255.255.255
     * @note Reads the interfaces of the laptop at each call, and keeps their addresses; never
     *       waits.
     * @return OK when one interface took it; FAILED when none did, or the link is not started,
     *         or the block is longer than BLOCK_SIZE, logged once per run of failures
     */
    [[nodiscard]] SendResult broadcast(std::span<const std::uint8_t> block) override;

    /**
     * @brief Get what the link dropped before it gave a block
     * @note A datagram has no framing of its own: only droppedOversize counts, a datagram longer
     *       than BLOCK_SIZE, on either socket. Callable from any thread.
     * @return The counts since start()
     */
    [[nodiscard]] TransportCounters counters() const override;

  private:
    /** @brief The loop of the thread: waits on both sockets, and receives what comes */
    void run(int discoverySocket, int dataSocket, AbsLinkListener &listener);

    /**
     * @brief Receive one datagram of a socket, and give its block to the listener, from its
     *        sender named as nameOf() says
     * @param socket The socket that has a datagram, or an error
     * @param buffer Where the datagram is received, BLOCK_SIZE bytes
     * @param listener Given the block
     */
    void receive(int socket, std::span<std::uint8_t> buffer, AbsLinkListener &listener);

    /**
     * @brief Get the address a datagram is named from
     * @note In the thread that receives. An address not known is read again from the system, at
     *       most once per ADDRESSES_READ_PERIOD.
     * @param ipv4 The address of its sender, in host order
     * @return INADDR_LOOPBACK for an address of the laptop, else the address itself
     */
    [[nodiscard]] std::uint32_t nameOf(std::uint32_t ipv4);

    /**
     * @brief Read the IPv4 interfaces of the laptop, and keep their addresses
     * @note The addresses kept stay as they were when the system does not list the interfaces.
     * @return The broadcast address of each interface up that has one, in host order; none when
     *         the system does not list them
     */
    std::vector<std::uint32_t> readInterfaces();

    /** @brief Tell whether an address is one of those kept of the laptop */
    [[nodiscard]] bool isOfTheLaptop(std::uint32_t ipv4);

  private:
    /** @brief The shortest time between two reads of the interfaces by the thread that receives,
     *         for datagrams from addresses not of the laptop */
    static constexpr std::chrono::seconds ADDRESSES_READ_PERIOD{1};

    diag::Logger m_logger;               ///< Logs as `udp`
    const std::uint16_t m_discoveryPort; ///< The port the socket of the discovery binds

    mutable std::mutex m_mutex;  ///< Guards the sockets and m_dataPort; never held while logging
    int m_discoverySocket{-1};   ///< The socket of the discovery, or -1 when not started
    int m_dataSocket{-1};        ///< The socket of the data, or -1 when not started
    std::uint16_t m_dataPort{0}; ///< The port of the socket of the data

    std::mutex m_addressesMutex;            ///< Guards m_addresses
    std::vector<std::uint32_t> m_addresses; ///< The IPv4 addresses of the laptop, in host order

    std::atomic<bool> m_stopping{false};         ///< Tells the thread that receives to end
    std::atomic<bool> m_sendFailing{false};      ///< The last send failed: the run is logged
    std::atomic<bool> m_broadcastFailing{false}; ///< The last broadcast failed: the run is logged
    std::atomic<std::uint32_t> m_droppedOversize{0}; ///< The datagrams longer than a block

    /** @name Used by the thread that receives only, set by start() before it is made */
    ///@{
    bool m_receiveFailing{false}; ///< The last receive failed: the run is logged
    /// When an oversize datagram was last logged
    std::optional<std::chrono::steady_clock::time_point> m_lastOversizeLog;
    /// When the interfaces were last read for a datagram from an address not known
    std::optional<std::chrono::steady_clock::time_point> m_lastAddressesRead;
    ///@}

    std::thread m_thread; ///< Receives, from start() to stop()
};

} // namespace quadrille::datalink
