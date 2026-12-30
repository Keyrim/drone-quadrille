#pragma once

#include "datalink/constants/bulk_constants.hpp"
#include "datalink/constants/datalink_constants.hpp"
#include "datalink/models/transport_counters.hpp"
#include "datalink/services/abs_bulk_link.hpp"
#include "datalink/services/abs_link.hpp"
#include "datalink/services/datagram_packer.hpp"
#include "datalink/types/neighbour.hpp"
#include "datalink/utilities/udp_frame.hpp"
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

class AbsBulkListener;
class AbsLinkListener;

/**
 * @brief The UDP link of the Wi-Fi module, over the sockets of lwIP: a datagram carries several
 *        frames, the neighbour is the IPv4 address and the port of the data of its sender
 * @note A datagram is the format byte, then each frame after its length on one byte
 *       (utilities/datagram_frame.hpp), as UdpLink sends it. send() holds the frames of one
 *       neighbour in one datagram, of the size given at construction at most, and sends it when a
 *       frame does not fit in it, a frame to another neighbour included, and at flush(). A
 *       broadcast goes at once, alone in its datagram. So does a bulk block or its
 *       acknowledgement, with no format byte.
 * @note Two sockets, on the address of the module. The socket of the discovery is bound to the
 *       port of the discovery (SO_REUSEADDR), and only receives. The socket of the data is bound
 *       to a port lwIP picks; it sends every frame and every broadcast, and receives the frames
 *       sent to this link. Both have SO_BROADCAST (the laptop sets it on its data socket only):
 *       this build of lwIP checks it on neither side (IP_SOF_BROADCAST and IP_SOF_BROADCAST_RECV
 *       are 0); a build that sets them needs it. A frame is never sent to the port of the
 *       discovery, which one socket of a machine only would get.
 * @note Knows nothing of the Wi-Fi: until the module has an address, a send fails, and the link
 *       layer counts it as lost. The stack of lwIP is started before start(), by
 *       esp_netif_init(), which the driver of the Wi-Fi calls.
 * @note One object, made at start-up, never destroyed. lwIP allocates the sockets in start(),
 *       and a buffer for each datagram sent or received. The datagram held, a broadcast and the
 *       datagram received are members, on no stack.
 * @note A receive task, made by the first start(), waits on both sockets with lwip_select(). It
 *       takes a datagram of UDP_DATAGRAM_SIZE bytes at most, whatever the size its sender packs
 *       to, and gives its frames to the listener once the whole datagram is checked. It drops a
 *       datagram longer, a bulk block of BULK_BLOCK_SIZE too, which the link only sends, or one
 *       whose frames do not cut, and logs each reason once per second at most. The task has the
 *       priority below the tasks of the clocks, above the task of datalink. Logs as `udp`.
 * @note A send hands the datagram to the task of lwIP, and waits for it to take it, not for the
 *       network.
 */
class EspUdpLink final : public AbsLink, public AbsBulkLink
{
  public:
    /** @brief The depth of the stack of the receive task, in bytes, as ESP-IDF counts it:
     *         lwip_select(), lwip_recvfrom(), a call of the listener, which queues the frame, and
     *         a log; minimumFreeStackBytes() measures what is left */
    static constexpr std::size_t STACK_DEPTH = 3584;

  public:
    /**
     * @brief Constructor; nothing of lwIP is touched, the mutexes are made
     * @param diag The logs; must outlive the link
     * @param discoveryPort The port of the discovery, that every node of the network binds and
     *        broadcasts to
     * @param datagramSize The most bytes of a datagram the link sends, from
     *        ONE_FRAME_DATAGRAM_SIZE, one frame per datagram, to UDP_DATAGRAM_SIZE
     */
    EspUdpLink(diag::DiagManager &diag,
               std::uint16_t discoveryPort,
               std::size_t datagramSize = UDP_DATAGRAM_SIZE);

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
     *       zero; the frames stop() dropped are still told by the next flush().
     * @param listener Given each frame received, until stop() returns
     * @return OK, or already started; NO_CONTEXT when the receive task could not be made, logged;
     *         NO_SOCKET when a socket could not be opened, set or bound, logged
     */
    [[nodiscard]] StartResult start(AbsLinkListener &listener) override;

    /**
     * @brief Stop the receive task, then close both sockets; a send after it fails
     * @note Returns once no call of the listener runs; nothing when not started. It waits for the
     *       task to see the request, at most the time the task waits on the sockets.
     * @note The datagram held is dropped, never sent: its frames are counted as refused by the
     *       next flush(), after a start again too.
     */
    void stop() override;

    /** @brief Does nothing: the link gives its frames from its own receive task */
    void receivePending() override;

    /** @brief Give the bulk blocks and their acknowledgements to a listener, in the receive task of
     * the link; each is alone in its datagram, whose first byte is its kind */
    void setBulkListener(AbsBulkListener *listener) override;

    /**
     * @brief Send a bulk block, alone in its datagram, at once
     * @param to The neighbour, as onBulkHeader() or a route gives it
     * @param block The header, then the payload, at most BULK_BLOCK_SIZE bytes
     * @return OK when the Wi-Fi driver took it, or lwIP while the route is not known; FAILED when
     *         it was refused, the buffers full for instance, or when the link is not started: not
     *         logged, the lane sends it again
     */
    [[nodiscard]] SendResult sendBulk(Neighbour to, std::span<const std::uint8_t> block) override;

    /** @brief Send an acknowledgement of bulk blocks, as sendBulk() does */
    [[nodiscard]] SendResult sendBulkAck(Neighbour to, std::span<const std::uint8_t> ack) override;

    /**
     * @brief Hold a frame in the datagram of its neighbour, which flush() sends
     * @note Called by the task of datalink only, never from an interrupt.
     * @note Sends the datagram held first, from the socket of the data, when the frame does not
     *       fit in it or is to another neighbour. A datagram lwIP refuses, the module with no
     *       address yet for instance, is counted by the next flush(), and logged once per run of
     *       failures.
     * @param to The neighbour, as onFrame() gave it: the address and the port of the data of a
     *        link
     * @param frame The bytes to send, 1 to FRAME_SIZE
     * @return OK when the frame is held; FAILED when the frame is empty or longer than
     *         FRAME_SIZE, logged each time; when the neighbour has the port of the discovery,
     *         which no frame is sent to, logged once per run of such refusals; when the link is
     *         not started, logged once per run of failures
     */
    [[nodiscard]] SendResult send(Neighbour to, std::span<const std::uint8_t> frame) override;

    /**
     * @brief Send a frame at once, alone in its datagram, from the socket of the data, to the port
     *        of the discovery at 255.255.255.255: the module has one interface
     * @note Called as send() is. The datagram held stays held.
     * @param frame The bytes to send, 1 to FRAME_SIZE
     * @return OK when lwIP took the datagram; FAILED when the frame is empty or longer than
     *         FRAME_SIZE, logged each time; when the link is not started, or lwIP refused it,
     *         logged once per run of failures
     */
    [[nodiscard]] SendResult broadcast(std::span<const std::uint8_t> frame) override;

    /**
     * @brief Send the datagram held, from the socket of the data, and hold none
     * @note Called as send() is. A datagram lwIP refuses is logged once per run of failures.
     * @return The frames send() answered OK since the last flush that lwIP refused, or that
     *         stop() dropped
     */
    [[nodiscard]] std::size_t flush() override;

    /**
     * @brief Get what the link dropped before it gave a frame
     * @note Only droppedOversize counts, a datagram longer than UDP_DATAGRAM_SIZE, and
     *       droppedMalformed, a datagram whose frames do not cut, on either socket. Takes no lock:
     *       it may be called under the lock of datalink.
     * @return The counts since start()
     */
    [[nodiscard]] TransportCounters counters() const override;

    /**
     * @brief Get the least stack the receive task has ever left free
     * @return The bytes, 0 when the task is not made
     */
    [[nodiscard]] std::uint32_t minimumFreeStackBytes() const;

  private:
    /** @brief Where the Wi-Fi frame starts in m_frame */
    static constexpr std::size_t FRAME_AT = 2;

    /** @brief A datagram handed to lwIP, or refused by it */
    struct Sent
    {
        std::size_t frames{0}; ///< Its frames; 0 when no datagram was sent
        int reason{0};         ///< 0 when lwIP took it, else the error number
    };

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
     * @brief Receive one datagram of a socket, and give its frames to the listener, in order
     * @param socket The socket that has a datagram, or an error
     */
    void receive(int socket);

    /**
     * @brief Send a datagram from the socket of the data
     * @note With m_socketsMutex held, the link started.
     * @param ipv4 The address to send to, in host order
     * @param port The port to send to, in host order
     * @param datagram The bytes of the datagram
     * @return 0 when lwIP took it; else the error number
     */
    [[nodiscard]] int sendTo(std::uint32_t ipv4,
                             std::uint16_t port,
                             std::span<const std::uint8_t> datagram) const;

    /**
     * @brief Send a bulk block to m_route, straight to the Wi-Fi driver in a Wi-Fi frame made here:
     *        lwIP takes several times as long
     * @note With m_socketsMutex held, the link started, m_route known.
     * @param block The block
     * @return true if the driver took it, false when it has no room
     */
    [[nodiscard]] bool sendFrame(std::span<const std::uint8_t> block);

    /**
     * @brief Make m_route the route to a neighbour, from the tables of lwIP: read again now and
     *        then, as an address changes hands
     * @note With m_socketsMutex held, the link started.
     * @param ipv4 The address of the neighbour, in host order
     * @param port Its port, in host order
     * @return true if it is known; false when lwIP does not know the MAC address of the next hop,
     *         which a datagram sent by lwIP makes it ask for
     */
    [[nodiscard]] bool findRoute(std::uint32_t ipv4, std::uint16_t port);

    /**
     * @brief Send the datagram held to its neighbour, then hold none; its frames are counted as
     *        refused when lwIP refuses it
     * @note With m_socketsMutex held, the link started, a datagram held.
     * @return The datagram sent, for report() once the mutex is released
     */
    [[nodiscard]] Sent sendHeld();

    /**
     * @brief Log a datagram lwIP refused, once per run of failures
     * @note With m_socketsMutex released: a log may come back into the link.
     * @param sent The datagram sent, or none
     */
    void report(const Sent &sent);

  private:
    diag::Logger m_logger;               ///< Logs as `udp`
    const std::uint16_t m_discoveryPort; ///< The port the socket of the discovery binds

    StaticSemaphore_t m_socketsMutexBuffer{};
    SemaphoreHandle_t m_socketsMutex{nullptr}; ///< Guards the values down to m_frame; never logs
    bool m_started{false};                     ///< Set by start(), cleared by stop()
    int m_discoverySocket{-1};                 ///< The socket of the discovery, or -1
    int m_dataSocket{-1};                      ///< The socket of the data, or -1
    std::uint16_t m_dataPort{0};               ///< The port of the socket of the data, or 0
    /// The frames held for one neighbour, while started; sent by send() or flush()
    DatagramPacker m_held;
    /// The frames send() answered OK since the last flush() that lwIP refused, or that stop()
    /// dropped; kept across a start again
    std::size_t m_refused{0};
    udpframe::Route m_route;     ///< Where the last bulk block went, when m_hasRoute
    bool m_hasRoute{false};      ///< m_route is read, at m_routeReadAt
    TickType_t m_routeReadAt{0}; ///< When m_route was read
    /// The Wi-Fi frame of a bulk block, behind two bytes that put the block on a word
    alignas(std::uint32_t)
        std::array<std::uint8_t, FRAME_AT + udpframe::HEADER_SIZE + BULK_BLOCK_SIZE> m_frame{};
    /// A broadcast, alone in its datagram
    std::array<std::uint8_t, ONE_FRAME_DATAGRAM_SIZE> m_alone{};

    /// Given each frame; written by start() and stop() while the task is parked
    AbsLinkListener *m_listener{nullptr};
    std::atomic<AbsBulkListener *> m_bulkListener{nullptr}; ///< nullptr: they are dropped
    std::array<StackType_t, STACK_DEPTH> m_stack{};
    StaticTask_t m_taskBuffer{};
    std::atomic<TaskHandle_t> m_task{nullptr}; ///< Written once by start(), read by any task
    StaticSemaphore_t m_endBuffer{};
    SemaphoreHandle_t m_end{nullptr}; ///< Given by the task when it leaves serve(), taken by stop()
    std::atomic<bool> m_serving{false}; ///< Set by start(), cleared by stop(); read by the task

    /// The last datagram sent was refused, or the last send found the link not started: the run
    /// is logged
    std::atomic<bool> m_sendFailing{false};
    /// The last send was to the port of the discovery: the run is logged
    std::atomic<bool> m_discoveryRefusing{false};
    std::atomic<bool> m_broadcastFailing{false}; ///< The last broadcast failed: the run is logged
    /// The datagrams longer than UDP_DATAGRAM_SIZE
    std::atomic<std::uint32_t> m_droppedOversize{0};
    std::atomic<std::uint32_t> m_droppedMalformed{0}; ///< The datagrams whose frames do not cut

    /** @name Used by the receive task only, set by start() before it is woken */
    ///@{
    bool m_receiveFailing{false};    ///< The last receive or wait failed: the run is logged
    bool m_oversizeLogged{false};    ///< An oversize datagram was logged, at m_lastOversizeLog
    TickType_t m_lastOversizeLog{0}; ///< When an oversize datagram was last logged
    /// A datagram whose frames do not cut was logged, at m_lastMalformedLog
    bool m_malformedLogged{false};
    TickType_t m_lastMalformedLog{0}; ///< When a datagram whose frames do not cut was last logged
    /// A datagram received: one byte more than the largest tells a longer one
    std::array<std::uint8_t, UDP_DATAGRAM_SIZE + 1> m_receiveBuffer{};
    ///@}
};

} // namespace quadrille::datalink
