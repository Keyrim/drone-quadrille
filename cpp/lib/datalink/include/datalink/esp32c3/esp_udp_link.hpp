#pragma once

#include "datalink/constants/datalink_constants.hpp"
#include "datalink/models/transport_counters.hpp"
#include "datalink/services/abs_link.hpp"
#include "datalink/types/neighbour.hpp"
#include "diag/services/logger.hpp"

#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/task.h>

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <span>

namespace quadrille::diag
{
class DiagManager;
}

namespace quadrille::datalink
{

class AbsLinkListener;

/**
 * @brief The UDP link of the Wi-Fi module, over the sockets of lwIP: one datagram is one block,
 *        the neighbour is the IPv4 address and the port of the data of its sender
 * @note Two sockets, on the address of the module. The socket of the discovery is bound to the
 *       port of the discovery (SO_REUSEADDR), and only receives. The socket of the data is bound
 *       to a port lwIP picks; it sends every block and every broadcast, and receives the blocks
 *       sent to this link. Both have SO_BROADCAST (the laptop sets it on its data socket only):
 *       this build of lwIP checks it on neither side (IP_SOF_BROADCAST and IP_SOF_BROADCAST_RECV
 *       are 0); a build that sets them needs it. A block is never sent to the port of the
 *       discovery, which one socket of a machine only would get.
 * @note Knows nothing of the Wi-Fi: until the module has an address, a send fails, and the link
 *       layer counts it as lost. The stack of lwIP is started before start(), by
 *       esp_netif_init(), which the driver of the Wi-Fi calls.
 * @note One object, made at start-up, never destroyed. lwIP allocates the sockets in start(),
 *       and a buffer for each datagram sent or received.
 * @note A receive task, made by the first start(), waits on both sockets with lwip_select() and
 *       gives each block to the listener; it drops a datagram longer than a block, and logs it
 *       once per second at most. The task has the priority below the tasks of the clocks, above
 *       the task of datalink. Logs as `udp`.
 * @note A send hands the datagram to the task of lwIP, and waits for it to take it, not for the
 *       network.
 */
class EspUdpLink final : public AbsLink
{
  public:
    /** @brief The depth of the stack of the receive task, in bytes, as ESP-IDF counts it:
     *         lwip_select(), lwip_recvfrom(), a call of the listener, which queues the block, and
     *         a log; minimumFreeStackBytes() measures what is left */
    static constexpr std::size_t STACK_DEPTH = 3584;

  public:
    /**
     * @brief Constructor; nothing of lwIP is touched, the mutexes are made
     * @param diag The logs; must outlive the link
     * @param discoveryPort The port of the discovery, that every node of the network binds and
     *        broadcasts to
     */
    EspUdpLink(diag::DiagManager &diag, std::uint16_t discoveryPort);

    /** @brief Never destroyed: lives as long as the program */
    ~EspUdpLink() override = default;

    EspUdpLink(const EspUdpLink &) = delete;
    EspUdpLink(EspUdpLink &&) = delete;
    EspUdpLink &operator=(const EspUdpLink &) = delete;
    EspUdpLink &operator=(EspUdpLink &&) = delete;

  public:
    /**
     * @brief Get the neighbour of an address and a port, as UdpLink::NeighbourOf() makes it
     * @param ipv4 The IPv4 address, in host order
     * @param port The UDP port, in host order
     * @return The neighbour: `(ipv4 << 16) | port`
     */
    [[nodiscard]] static Neighbour NeighbourOf(std::uint32_t ipv4, std::uint16_t port);

    /**
     * @brief Get the port of the socket of the data, which the neighbours send to
     * @return The port, in host order; 0 when the link is not started
     */
    [[nodiscard]] std::uint16_t dataPort() const;

  public:
    /**
     * @brief Make the receive task, if not yet, open both sockets, bind them, and start receiving
     * @note Started again after stop(), the link gives the task the new listener, and counts from
     *       zero.
     * @param listener Given each block received, until stop() returns
     * @return OK, or already started; NO_CONTEXT when the receive task could not be made, logged;
     *         NO_SOCKET when a socket could not be opened, set or bound, logged
     */
    [[nodiscard]] StartResult start(AbsLinkListener &listener) override;

    /**
     * @brief Stop the receive task, then close both sockets; a send after it fails
     * @note Returns once no call of the listener runs; nothing when not started. It waits for the
     *       task to see the request, at most the time the task waits on the sockets.
     */
    void stop() override;

    /**
     * @brief Send a block in a datagram from the socket of the data
     * @note Called by the task of datalink only, never from an interrupt.
     * @param to The neighbour, as onFrame() gave it: the address and the port of the data of a
     *        link
     * @param block The bytes to send, at most BLOCK_SIZE
     * @return OK when lwIP took the datagram; FAILED when the block is longer than BLOCK_SIZE,
     *         logged each time; when the neighbour has the port of the discovery, which no block
     *         is sent to, logged once per run of such refusals; when the link is not started, or
     *         lwIP refused it, the module with no address yet for instance, logged once per run of
     *         failures
     */
    [[nodiscard]] SendResult send(Neighbour to, std::span<const std::uint8_t> block) override;

    /**
     * @brief Send a block, from the socket of the data, to the port of the discovery at
     *        255.255.255.255: the module has one interface
     * @note Called as send() is.
     * @param block The bytes to send, at most BLOCK_SIZE
     * @return OK when lwIP took the datagram; FAILED when the block is longer than BLOCK_SIZE,
     *         logged each time; when the link is not started, or lwIP refused it, logged once per
     *         run of failures
     */
    [[nodiscard]] SendResult broadcast(std::span<const std::uint8_t> block) override;

    /** @brief Does nothing yet: send() hands each block to the system at once; always returns 0 */
    [[nodiscard]] std::size_t flush() override;

    /**
     * @brief Get what the link dropped before it gave a block
     * @note A datagram has no framing of its own: only droppedOversize counts, a datagram longer
     *       than BLOCK_SIZE, on either socket. Takes no lock: it may be called under the lock of
     *       datalink.
     * @return The counts since start()
     */
    [[nodiscard]] TransportCounters counters() const override;

    /**
     * @brief Get the least stack the receive task has ever left free
     * @return The bytes, 0 when the task is not made
     */
    [[nodiscard]] std::uint32_t minimumFreeStackBytes() const;

  private:
    /**
     * @brief The entry of the receive task
     * @param link The EspUdpLink, as xTaskCreateStatic() gives it
     */
    static void TaskEntry(void *link);

    /** @brief The loop of the receive task: waits for a start, then serves the sockets until the
     *         stop */
    [[noreturn]] void run();

    /** @brief Wait on both sockets and receive what comes, until stop() asks to end */
    void serve();

    /**
     * @brief Receive one datagram of a socket, and give its block to the listener
     * @param socket The socket that has a datagram, or an error
     */
    void receive(int socket);

    /**
     * @brief Send a datagram from the socket of the data
     * @param ipv4 The address to send to, in host order
     * @param port The port to send to, in host order
     * @param block The bytes of the datagram
     * @return 0 when lwIP took it; else the error number, ENOTCONN when the link is not started
     */
    [[nodiscard]] int sendTo(std::uint32_t ipv4,
                             std::uint16_t port,
                             std::span<const std::uint8_t> block);

  private:
    diag::Logger m_logger;               ///< Logs as `udp`
    const std::uint16_t m_discoveryPort; ///< The port the socket of the discovery binds

    StaticSemaphore_t m_socketsMutexBuffer{};
    SemaphoreHandle_t m_socketsMutex{nullptr}; ///< Guards the four values below; never logs
    bool m_started{false};                     ///< Set by start(), cleared by stop()
    int m_discoverySocket{-1};                 ///< The socket of the discovery, or -1
    int m_dataSocket{-1};                      ///< The socket of the data, or -1
    std::uint16_t m_dataPort{0};               ///< The port of the socket of the data, or 0

    /// Given each block; written by start() and stop() while the task is parked
    AbsLinkListener *m_listener{nullptr};
    std::array<StackType_t, STACK_DEPTH> m_stack{};
    StaticTask_t m_taskBuffer{};
    std::atomic<TaskHandle_t> m_task{nullptr}; ///< Written once by start(), read by any task
    StaticSemaphore_t m_endBuffer{};
    SemaphoreHandle_t m_end{nullptr}; ///< Given by the task when it leaves serve(), taken by stop()
    std::atomic<bool> m_serving{false}; ///< Set by start(), cleared by stop(); read by the task

    std::atomic<bool> m_sendFailing{false}; ///< The last send failed: the run is logged
    /// The last send was to the port of the discovery: the run is logged
    std::atomic<bool> m_discoveryRefusing{false};
    std::atomic<bool> m_broadcastFailing{false}; ///< The last broadcast failed: the run is logged
    std::atomic<std::uint32_t> m_droppedOversize{0}; ///< The datagrams longer than a block

    /** @name Used by the receive task only, set by start() before it is woken */
    ///@{
    bool m_receiveFailing{false};    ///< The last receive or wait failed: the run is logged
    bool m_oversizeLogged{false};    ///< An oversize datagram was logged, at m_lastOversizeLog
    TickType_t m_lastOversizeLog{0}; ///< When an oversize datagram was last logged
    /// A datagram received: one byte more than a block tells a longer one
    std::array<std::uint8_t, BLOCK_SIZE + 1> m_receiveBuffer{};
    ///@}
};

} // namespace quadrille::datalink
