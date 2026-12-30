#pragma once

#include "datalink/constants/datalink_constants.hpp"
#include "datalink/models/transport_counters.hpp"
#include "datalink/services/abs_bulk_link.hpp"
#include "datalink/services/abs_link.hpp"
#include "datalink/services/datagram_packer.hpp"
#include "datalink/types/neighbour.hpp"
#include "diag/services/logger.hpp"

#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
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

class AbsBulkListener;
class AbsLinkListener;

/**
 * @brief A link over UDP on the laptop: a datagram carries several frames, the neighbour is the
 *        IPv4 address and the port of the data of its sender
 * @note A datagram is the format byte, then each frame after its length on one byte
 *       (utilities/datagram_frame.hpp). send() holds the frames of one neighbour in one datagram,
 *       of the size given at construction at most, and sends it when a frame does not fit in it, a
 *       frame to another neighbour included, and at flush(). A broadcast goes at once, alone in
 *       its datagram. So does a bulk block or its acknowledgement, with no format byte.
 * @note Two sockets, on every address of the laptop. The socket of the discovery is bound to the
 *       port of the discovery, shared by every link of the laptop (SO_REUSEADDR), and only
 *       receives: each link gets every broadcast. The socket of the data is bound to a port the
 *       system picks; it sends every frame and every broadcast, and receives the frames sent to
 *       this link. A frame is never sent to the port of the discovery, which one socket of the
 *       laptop only would get.
 * @note A datagram from an address of the laptop is named as from 127.0.0.1, with its port: two
 *       links of the laptop name each other the same whatever interface a datagram took, and a
 *       link heard by every interface is one neighbour.
 * @note Receives in a thread of its own, which waits on both sockets. It takes a datagram of
 *       UDP_DATAGRAM_SIZE bytes at most, whatever the size its sender packs to, and gives its
 *       frames once the whole datagram is checked; for a bulk block, BULK_BLOCK_SIZE at most. It
 *       drops a datagram longer, or one whose frames do not cut, and logs each reason once per
 *       second at most, whatever else arrives. Logs as `udp`.
 */
class UdpLink : public AbsLink, public AbsBulkLink
{
  public:
    /**
     * @brief Constructor; nothing is opened
     * @param diag The logs; must outlive the link
     * @param discoveryPort The port of the discovery, that every node of the network binds and
     *        broadcasts to
     * @param datagramSize The most bytes of a datagram the link sends, from
     *        ONE_FRAME_DATAGRAM_SIZE, one frame per datagram, to UDP_DATAGRAM_SIZE
     */
    UdpLink(diag::DiagManager &diag,
            std::uint16_t discoveryPort,
            std::size_t datagramSize = UDP_DATAGRAM_SIZE);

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

    /**
     * @brief Stop the thread, then close both sockets; a send after it fails
     * @note The datagram held is dropped, never sent: its frames are counted as refused by the
     *       next flush(), after a start again too.
     */
    void stop() override;

    /** @brief Does nothing: the link gives its frames from its own receive thread */
    void receivePending() override;

    /** @brief Give the bulk blocks and their acknowledgements to a listener, in the thread of the
     *         link; each is alone in its datagram, whose first byte is its kind */
    void setBulkListener(AbsBulkListener *listener) override;

    /**
     * @brief Send a bulk block, alone in its datagram, at once
     * @param to The neighbour, as onBulkHeader() or a route gives it
     * @param block The header, then the payload, at most BULK_BLOCK_SIZE bytes
     * @return OK when the system took it; FAILED when it refused it, its buffers full for instance,
     * or when the link is not started: not logged, the lane sends it again
     */
    [[nodiscard]] SendResult sendBulk(Neighbour to, std::span<const std::uint8_t> block) override;

    /** @brief Send an acknowledgement of bulk blocks, as sendBulk() does */
    [[nodiscard]] SendResult sendBulkAck(Neighbour to, std::span<const std::uint8_t> ack) override;

    /**
     * @brief Hold a frame in the datagram of its neighbour, which flush() sends
     * @note Sends the datagram held first, from the socket of the data and without waiting, when
     *       the frame does not fit in it or is to another neighbour. A datagram the system
     *       refuses is counted by the next flush(), and logged once per run of failures. May be
     *       called after stop() returned: it then returns FAILED.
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
     *        of the discovery at the broadcast address of each IPv4 interface up that has one, and
     *        at 127.255.255.255
     * @note The datagram held stays held. Reads the interfaces of the laptop at each call while
     *       started, and keeps their addresses; never waits.
     * @param frame The bytes to send, 1 to FRAME_SIZE
     * @return OK when one address took it; FAILED when none did, the link is not started, or
     *         the frame is empty or longer than FRAME_SIZE. An address that refuses it is logged
     *         once per run of failures of that address, whether the others took it or not; a link
     *         not started, once per run of failures; a frame empty or too long, each time
     */
    [[nodiscard]] SendResult broadcast(std::span<const std::uint8_t> frame) override;

    /**
     * @brief Send the datagram held, from the socket of the data and without waiting, and hold
     *        none
     * @note A datagram the system refuses is logged once per run of failures.
     * @return The frames send() answered OK since the last flush that the system refused, or that
     *         stop() dropped
     */
    [[nodiscard]] std::size_t flush() override;

    /**
     * @brief Get what the link dropped before it gave a frame
     * @note Only droppedOversize counts, a datagram longer than UDP_DATAGRAM_SIZE, or than
     *       BULK_BLOCK_SIZE for a bulk block, and droppedMalformed, a datagram whose frames do not
     *       cut, on either socket. Callable from any thread.
     * @return The counts since start()
     */
    [[nodiscard]] TransportCounters counters() const override;

  private:
    /** @brief A datagram handed to the system, or refused by it */
    struct Sent
    {
        std::size_t frames{0}; ///< Its frames; 0 when no datagram was sent
        int reason{0};         ///< 0 when the system took it, else the error number of the system
    };

    /** @brief An address that refused a broadcast, and why */
    struct BroadcastFailure
    {
        std::uint32_t address{0}; ///< The broadcast address, in host order
        int reason{0};            ///< The error number of the system
    };

    /**
     * @brief The loop of the thread: waits on both sockets, and receives what comes
     * @param discoverySocket The socket of the discovery, open until the thread ends
     * @param dataSocket The socket of the data, open until the thread ends
     * @param listener Given each frame received
     */
    void run(int discoverySocket, int dataSocket, AbsLinkListener &listener);

    /**
     * @brief Send a datagram from the socket of the data, without waiting
     * @note With the mutex held, the link started.
     * @param ipv4 The address to send to, in host order
     * @param port The port to send to, in host order
     * @param datagram The bytes of the datagram
     * @return 0 when the system took it; else the error number of the system
     */
    [[nodiscard]] int sendTo(std::uint32_t ipv4,
                             std::uint16_t port,
                             std::span<const std::uint8_t> datagram) const;

    /**
     * @brief Send the datagram held to its neighbour, then hold none; its frames are counted as
     *        refused when the system refuses it
     * @note With the mutex held, the link started, a datagram held.
     * @return The datagram sent, for report() once the mutex is released
     */
    [[nodiscard]] Sent sendHeld();

    /**
     * @brief Log a datagram the system refused, once per run of failures
     * @note With the mutex released: a log may come back into the link.
     * @param sent The datagram sent, or none
     */
    void report(const Sent &sent);

    /**
     * @brief Get the failures whose address did not refuse the broadcast before, which start a
     *        run of failures, then keep the addresses that refused this one
     * @note From broadcast() only, with the mutex held.
     * @param failures The addresses that refused this broadcast, each with why
     * @return The failures to log
     */
    [[nodiscard]] std::vector<BroadcastFailure> newBroadcastFailures(
        const std::vector<BroadcastFailure> &failures);

    /**
     * @brief Receive one datagram of a socket, and give its frames to the listener, in order,
     *        from its sender named as nameOf() says
     * @param socket The socket that has a datagram, or an error
     * @param buffer Where the datagram is received, BULK_BLOCK_SIZE bytes
     * @param listener Given the frames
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

    /**
     * @brief Tell whether an address is one of those kept of the laptop
     * @param ipv4 The address, in host order
     * @return true if the laptop had it when its interfaces were last read
     */
    [[nodiscard]] bool isOfTheLaptop(std::uint32_t ipv4);

  private:
    /** @brief The shortest time between two reads of the interfaces by the thread that receives,
     *         for datagrams from addresses not of the laptop */
    static constexpr std::chrono::seconds ADDRESSES_READ_PERIOD{1};

    diag::Logger m_logger;               ///< Logs as `udp`
    const std::uint16_t m_discoveryPort; ///< The port the socket of the discovery binds

    /// Guards the sockets, m_dataPort, m_held, m_refused, m_alone and m_failingBroadcasts; never
    /// held while logging
    mutable std::mutex m_mutex;
    int m_discoverySocket{-1};   ///< The socket of the discovery, or -1 when not started
    int m_dataSocket{-1};        ///< The socket of the data, or -1 when not started
    std::uint16_t m_dataPort{0}; ///< The port of the socket of the data
    /// The frames held for one neighbour, while started; sent by send() or flush()
    DatagramPacker m_held;
    /// The frames send() answered OK since the last flush() that the system refused, or that
    /// stop() dropped; kept across a start again
    std::size_t m_refused{0};
    /// A broadcast, alone in its datagram
    std::array<std::uint8_t, ONE_FRAME_DATAGRAM_SIZE> m_alone{};

    /// Guards m_addresses; taken with m_mutex held by broadcast(), never the other way round
    std::mutex m_addressesMutex;
    std::vector<std::uint32_t> m_addresses; ///< The IPv4 addresses of the laptop, in host order

    std::atomic<AbsBulkListener *> m_bulkListener{nullptr}; ///< nullptr: they are dropped
    std::atomic<bool> m_stopping{false}; ///< Tells the thread that receives to end
    /// The last datagram sent was refused, or the last send found the link not started: the run
    /// is logged
    std::atomic<bool> m_sendFailing{false};
    /// The last send was to the port of the discovery: the run is logged
    std::atomic<bool> m_discoveryRefusing{false};
    /// The last broadcast found the link not started: the run is logged
    std::atomic<bool> m_broadcastFailing{false};
    /// The datagrams longer than UDP_DATAGRAM_SIZE, or than BULK_BLOCK_SIZE for a bulk block
    std::atomic<std::uint32_t> m_droppedOversize{0};
    std::atomic<std::uint32_t> m_droppedMalformed{0}; ///< The datagrams whose frames do not cut

    /// The broadcast addresses that refused the last broadcast, in host order: their run is
    /// logged. Cleared by start().
    std::vector<std::uint32_t> m_failingBroadcasts;

    /** @name Used by the thread that receives only, set by start() before it is made */
    ///@{
    bool m_receiveFailing{false}; ///< The last receive failed: the run is logged
    /// When an oversize datagram was last logged
    std::optional<std::chrono::steady_clock::time_point> m_lastOversizeLog;
    /// When a datagram whose frames do not cut was last logged
    std::optional<std::chrono::steady_clock::time_point> m_lastMalformedLog;
    /// When the interfaces were last read for a datagram from an address not known
    std::optional<std::chrono::steady_clock::time_point> m_lastAddressesRead;
    ///@}

    std::thread m_thread; ///< Receives, from start() to stop()
};

} // namespace quadrille::datalink
