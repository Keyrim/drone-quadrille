#include "datalink/esp32c3/esp_udp_link.hpp"

#include "datalink/constants/bulk_constants.hpp"
#include "datalink/constants/datalink_constants.hpp"
#include "datalink/models/transport_counters.hpp"
#include "datalink/services/abs_bulk_listener.hpp"
#include "datalink/services/abs_link.hpp"
#include "datalink/services/abs_link_listener.hpp"
#include "datalink/types/neighbour.hpp"
#include "datalink/utilities/bulk_codec.hpp"
#include "datalink/utilities/bulk_datagram.hpp"
#include "datalink/utilities/datagram_frame.hpp"
#include "datalink/utilities/udp_frame.hpp"
#include "diag/services/diag_manager.hpp"

#include <esp_err.h>
#include <esp_netif.h>
#include <esp_private/wifi.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/task.h>
#include <lwip/etharp.h>
#include <lwip/ip4.h>
#include <lwip/netif.h>
#include <lwip/sockets.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <bit>
#include <cerrno>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <span>
#include <utility>

namespace quadrille::datalink
{

namespace
{

    /** @brief The priority of the receive task: below the tasks of the clocks, above the task of
     *         datalink, so that it is never late behind its work */
    constexpr UBaseType_t TASK_PRIORITY = configMAX_PRIORITIES - 4U;

    /** @brief How long the task waits on the sockets before it looks whether stop() asked it to
     *         end, in microseconds: the most stop() waits */
    constexpr long SELECT_WAIT_US = 20'000;

    /** @brief The pause after a wait or a receive failed for another reason than no datagram, so
     *         that a socket that fails at once does not make the task spin */
    constexpr TickType_t FAILURE_PAUSE = pdMS_TO_TICKS(10);

    /** @brief The shortest time between two logs of a datagram dropped for one reason, so that a
     *         flood of them does not flood the logs */
    constexpr TickType_t DROP_LOG_PERIOD = pdMS_TO_TICKS(1000);

    /** @brief The address a broadcast goes to: the one interface of the module */
    constexpr std::uint32_t BROADCAST_ADDRESS = 0xFFFFFFFF;

    /** @brief How long the route of the bulk blocks is kept before it is read again */
    constexpr TickType_t ROUTE_PERIOD = pdMS_TO_TICKS(1000);

    constexpr unsigned PORT_BITS = 16;
    constexpr std::uint64_t PORT_MASK = 0xFFFF;
    constexpr unsigned BITS_PER_OCTET = 8;

    // The order of the bytes is converted octet by octet, from the bytes in memory, which are in
    // the order of the network: the result does not depend on the headers included before. The
    // htonl() and ntohs() of lwIP do swap, as its arch.h defines LITTLE_ENDIAN and BIG_ENDIAN
    // itself. esp_netif_htonl() swaps nothing when esp_netif_ip_addr.h comes before any header
    // of lwIP: under ISO C++, BYTE_ORDER and BIG_ENDIAN are then both undefined, so equal.

    /** @brief An IPv4 address of lwIP, its bytes in the order of the network, in host order */
    std::uint32_t hostAddress(std::uint32_t network)
    {
        const auto octets = std::bit_cast<std::array<std::uint8_t, 4>>(network);
        return (static_cast<std::uint32_t>(octets[0]) << (3 * BITS_PER_OCTET)) |
               (static_cast<std::uint32_t>(octets[1]) << (2 * BITS_PER_OCTET)) |
               (static_cast<std::uint32_t>(octets[2]) << BITS_PER_OCTET) |
               static_cast<std::uint32_t>(octets[3]);
    }

    /** @brief An IPv4 address in host order, as lwIP takes it, its bytes in the order of the
     *         network */
    std::uint32_t networkAddress(std::uint32_t host)
    {
        const std::array<std::uint8_t, 4> octets{
            static_cast<std::uint8_t>(host >> (3 * BITS_PER_OCTET)),
            static_cast<std::uint8_t>(host >> (2 * BITS_PER_OCTET)),
            static_cast<std::uint8_t>(host >> BITS_PER_OCTET),
            static_cast<std::uint8_t>(host),
        };
        return std::bit_cast<std::uint32_t>(octets);
    }

    /** @brief A port of lwIP, its bytes in the order of the network, in host order */
    std::uint16_t hostPort(std::uint16_t network)
    {
        const auto octets = std::bit_cast<std::array<std::uint8_t, 2>>(network);
        return static_cast<std::uint16_t>((octets[0] << BITS_PER_OCTET) | octets[1]);
    }

    /** @brief A port in host order, as lwIP takes it, its bytes in the order of the network */
    std::uint16_t networkPort(std::uint16_t host)
    {
        const std::array<std::uint8_t, 2> octets{
            static_cast<std::uint8_t>(host >> BITS_PER_OCTET),
            static_cast<std::uint8_t>(host),
        };
        return std::bit_cast<std::uint16_t>(octets);
    }

    /**
     * @brief Tell whether a datagram dropped is logged: once per DROP_LOG_PERIOD at most, whatever
     *        arrives between
     * @param logged Whether a datagram dropped for the same reason was logged; set when this one is
     * @param last When it was last logged; set to now when this one is
     * @return true when it is logged
     */
    bool logsTheDrop(bool &logged, TickType_t &last)
    {
        const TickType_t now = xTaskGetTickCount();
        if (logged && now - last < DROP_LOG_PERIOD)
        {
            return false;
        }
        logged = true;
        last = now;
        return true;
    }

    /** @brief A socket address of IPv4, an address and a port in host order */
    sockaddr_in socketAddress(std::uint32_t ipv4, std::uint16_t port)
    {
        sockaddr_in address{};
        address.sin_len = sizeof(address);
        address.sin_family = AF_INET;
        address.sin_port = networkPort(port);
        address.sin_addr.s_addr = networkAddress(ipv4);
        return address;
    }

    /** @brief The address of a socket address, as the functions of sockets take it */
    sockaddr *generic(sockaddr_in &address)
    {
        // The interface of the sockets is made of this cast.
        return reinterpret_cast<sockaddr *>(&address); // NOLINT(*-pro-type-reinterpret-cast)
    }

    /**
     * @brief Open a socket of UDP, with SO_BROADCAST, bound to a port of the address of the module
     * @param shared Whether the port is shared with SO_REUSEADDR
     * @param port The port to bind, 0 for one lwIP picks; set to the port bound
     * @param reason Set to the error number when it fails
     * @return The socket, or -1 when it fails
     */
    int openSocket(bool shared, std::uint16_t &port, int &reason)
    {
        const int sock = ::socket(AF_INET, SOCK_DGRAM, 0);
        if (sock < 0)
        {
            reason = errno;
            return -1;
        }
        const int on = 1;
        sockaddr_in address = socketAddress(0, port);
        socklen_t length = sizeof(address);
        if (::setsockopt(sock, SOL_SOCKET, SO_BROADCAST, &on, sizeof(on)) != 0 ||
            (shared && ::setsockopt(sock, SOL_SOCKET, SO_REUSEADDR, &on, sizeof(on)) != 0) ||
            ::bind(sock, generic(address), sizeof(address)) != 0 ||
            ::getsockname(sock, generic(address), &length) != 0)
        {
            reason = errno;
            ::closesocket(sock);
            return -1;
        }
        port = hostPort(address.sin_port);
        return sock;
    }

    /**
     * @brief Complete a route from the tables of lwIP, in its task
     * @param context The udpframe::Route: its toIpv4 is given
     * @return ESP_OK if the MAC address of the next hop is known
     */
    esp_err_t completeRoute(void *context)
    {
        udpframe::Route &route = *static_cast<udpframe::Route *>(context);
        const ip4_addr_t to{.addr = networkAddress(route.toIpv4)};
        netif *const interface = ip4_route(&to);
        if (interface == nullptr)
        {
            return ESP_ERR_NOT_FOUND;
        }
        const ip4_addr_t own = *netif_ip4_addr(interface);
        const std::uint32_t mask = netif_ip4_netmask(interface)->addr;
        const bool isNear = (to.addr & mask) == (own.addr & mask);
        const ip4_addr_t *const next = isNear ? &to : netif_ip4_gw(interface);
        eth_addr *mac = nullptr;
        const ip4_addr_t *found = nullptr;
        if (etharp_find_addr(interface, next, &mac, &found) < 0)
        {
            return ESP_ERR_NOT_FOUND;
        }
        std::ranges::copy(mac->addr, route.toMac.begin());
        std::ranges::copy(std::span{interface->hwaddr}.first<ETH_HWADDR_LEN>(),
                          route.fromMac.begin());
        route.fromIpv4 = hostAddress(own.addr);
        return ESP_OK;
    }
} // namespace

EspUdpLink::EspUdpLink(diag::DiagManager &diag,
                       std::uint16_t discoveryPort,
                       std::size_t datagramSize)
    : m_logger(diag.createLogger("udp")),
      m_discoveryPort(discoveryPort),
      m_socketsMutex(xSemaphoreCreateMutexStatic(&m_socketsMutexBuffer)),
      m_held(datagramSize),
      m_end(xSemaphoreCreateBinaryStatic(&m_endBuffer))
{
}

Neighbour EspUdpLink::NeighbourOf(std::uint32_t ipv4, std::uint16_t port)
{
    return (static_cast<Neighbour>(ipv4) << PORT_BITS) | port;
}

std::uint16_t EspUdpLink::dataPort() const
{
    xSemaphoreTake(m_socketsMutex, portMAX_DELAY);
    const std::uint16_t port = m_dataPort;
    xSemaphoreGive(m_socketsMutex);
    return port;
}

EspUdpLink::StartResult EspUdpLink::start(AbsLinkListener &listener)
{
    xSemaphoreTake(m_socketsMutex, portMAX_DELAY);
    const bool started = m_started;
    xSemaphoreGive(m_socketsMutex);
    if (started)
    {
        return StartResult::OK;
    }
    if (m_task.load() == nullptr)
    {
        const TaskHandle_t task = xTaskCreateStatic(&EspUdpLink::TaskEntry,
                                                    "udp",
                                                    STACK_DEPTH,
                                                    this,
                                                    TASK_PRIORITY,
                                                    m_stack.data(),
                                                    &m_taskBuffer);
        if (task == nullptr)
        {
            m_logger.error() << "the task that receives was not made";
            return StartResult::NO_CONTEXT;
        }
        m_task.store(task);
    }

    int reason = 0;
    std::uint16_t discoveryPort = m_discoveryPort;
    const int discovery = openSocket(true, discoveryPort, reason);
    if (discovery < 0)
    {
        m_logger.error() << "the socket of the discovery, port " << m_discoveryPort
                         << ", is not ready: " << std::strerror(reason);
        return StartResult::NO_SOCKET;
    }
    std::uint16_t port = 0;
    const int data = openSocket(false, port, reason);
    if (data < 0)
    {
        ::closesocket(discovery);
        m_logger.error() << "the socket of the data is not ready: " << std::strerror(reason);
        return StartResult::NO_SOCKET;
    }

    // The task is parked: nothing else touches these until it is woken below.
    m_listener = &listener;
    m_receiveFailing = false;
    m_oversizeLogged = false;
    m_malformedLogged = false;
    m_droppedOversize.store(0);
    m_droppedMalformed.store(0);
    m_sendFailing.store(false);
    m_discoveryRefusing.store(false);
    m_broadcastFailing.store(false);
    xSemaphoreTake(m_socketsMutex, portMAX_DELAY);
    m_discoverySocket = discovery;
    m_dataSocket = data;
    m_dataPort = port;
    // The route kept holds the port of the socket before, where no acknowledgement comes any more.
    m_hasRoute = false;
    m_started = true;
    xSemaphoreGive(m_socketsMutex);

    m_serving.store(true);
    xTaskNotifyGive(m_task.load());
    return StartResult::OK;
}

void EspUdpLink::stop()
{
    // From here, a send refuses: it never uses the socket of the data again. A send in progress
    // ends first, as it holds the mutex.
    xSemaphoreTake(m_socketsMutex, portMAX_DELAY);
    const bool started = m_started;
    m_started = false;
    // Never sent: refused, as the next flush() tells. A start again sends nothing of it.
    m_refused += m_held.frames();
    m_held.clear();
    xSemaphoreGive(m_socketsMutex);
    if (!started)
    {
        return;
    }
    // The task ends the receive in progress, then leaves: no call of the listener runs after it
    // gives m_end, and it uses the sockets no more.
    m_serving.store(false);
    xSemaphoreTake(m_end, portMAX_DELAY);
    xSemaphoreTake(m_socketsMutex, portMAX_DELAY);
    const int discovery = m_discoverySocket;
    const int data = m_dataSocket;
    m_discoverySocket = -1;
    m_dataSocket = -1;
    m_dataPort = 0;
    xSemaphoreGive(m_socketsMutex);
    ::closesocket(discovery);
    ::closesocket(data);
    m_listener = nullptr;
}

void EspUdpLink::receivePending()
{
}

AbsLink::SendResult EspUdpLink::send(Neighbour to, std::span<const std::uint8_t> frame)
{
    if (frame.empty())
    {
        // Its length, 0, would make its whole datagram dropped where it arrives.
        m_logger.error() << "an empty frame is refused";
        return SendResult::FAILED;
    }
    if (frame.size() > FRAME_SIZE)
    {
        m_logger.error() << "a frame of " << frame.size() << " bytes is longer than FRAME_SIZE";
        return SendResult::FAILED;
    }
    const auto port = static_cast<std::uint16_t>(to & PORT_MASK);
    if (port == m_discoveryPort)
    {
        // In unicast, one socket of the machine only would get it, not each link of the machine.
        if (!m_discoveryRefusing.exchange(true))
        {
            m_logger.warning() << "a frame to the port of the discovery, " << port
                               << ", is refused";
        }
        return SendResult::FAILED;
    }
    m_discoveryRefusing.store(false);
    Sent held;
    xSemaphoreTake(m_socketsMutex, portMAX_DELAY);
    const bool started = m_started;
    if (started)
    {
        // The datagram held goes first when the frame does not fit in it: no room left, or
        // another neighbour.
        if (!m_held.fits(to, frame.size()))
        {
            held = sendHeld();
        }
        m_held.append(to, frame);
    }
    // Released before logging: a log may come back into the link.
    xSemaphoreGive(m_socketsMutex);
    if (!started)
    {
        if (!m_sendFailing.exchange(true))
        {
            m_logger.warning() << "a frame was not sent: " << std::strerror(ENOTCONN);
        }
        return SendResult::FAILED;
    }
    report(held);
    return SendResult::OK;
}

AbsLink::SendResult EspUdpLink::broadcast(std::span<const std::uint8_t> frame)
{
    if (frame.empty())
    {
        // Its length, 0, would make its datagram dropped where it arrives.
        m_logger.error() << "an empty broadcast is refused";
        return SendResult::FAILED;
    }
    if (frame.size() > FRAME_SIZE)
    {
        m_logger.error() << "a broadcast of " << frame.size() << " bytes is longer than FRAME_SIZE";
        return SendResult::FAILED;
    }
    int reason = ENOTCONN;
    xSemaphoreTake(m_socketsMutex, portMAX_DELAY);
    if (m_started)
    {
        // Alone and at once: the datagram held stays for its neighbour. One address: a broadcast
        // is taken or refused as a whole.
        reason = sendTo(BROADCAST_ADDRESS, m_discoveryPort, framing::datagramOfOne(frame, m_alone));
    }
    // Released before logging: a log may come back into the link.
    xSemaphoreGive(m_socketsMutex);
    if (reason == 0)
    {
        m_broadcastFailing.store(false);
        return SendResult::OK;
    }
    if (!m_broadcastFailing.exchange(true))
    {
        m_logger.warning() << "a broadcast was not sent: " << std::strerror(reason);
    }
    return SendResult::FAILED;
}

void EspUdpLink::setBulkListener(AbsBulkListener *listener)
{
    m_bulkListener.store(listener, std::memory_order_release);
}

AbsLink::SendResult EspUdpLink::sendBulk(Neighbour to, std::span<const std::uint8_t> block)
{
    xSemaphoreTake(m_socketsMutex, portMAX_DELAY);
    const auto ipv4 = static_cast<std::uint32_t>(to >> PORT_BITS);
    const auto port = static_cast<std::uint16_t>(to & PORT_MASK);
    const bool isSent =
        m_started && (findRoute(ipv4, port) ? sendFrame(block) : sendTo(ipv4, port, block) == 0);
    xSemaphoreGive(m_socketsMutex);
    return isSent ? SendResult::OK : SendResult::FAILED;
}

AbsLink::SendResult EspUdpLink::sendBulkAck(Neighbour to, std::span<const std::uint8_t> ack)
{
    return sendBulk(to, ack);
}

std::size_t EspUdpLink::flush()
{
    Sent held;
    xSemaphoreTake(m_socketsMutex, portMAX_DELAY);
    // A datagram is held only while started: stop() drops it.
    if (!m_held.empty())
    {
        held = sendHeld();
    }
    const std::size_t refused = std::exchange(m_refused, 0);
    // Released before logging: a log may come back into the link.
    xSemaphoreGive(m_socketsMutex);
    report(held);
    return refused;
}

int EspUdpLink::sendTo(std::uint32_t ipv4,
                       std::uint16_t port,
                       std::span<const std::uint8_t> datagram) const
{
    sockaddr_in address = socketAddress(ipv4, port);
    if (::sendto(m_dataSocket,
                 datagram.data(),
                 datagram.size(),
                 MSG_DONTWAIT,
                 generic(address),
                 sizeof(address)) < 0)
    {
        return errno;
    }
    return 0;
}

bool EspUdpLink::findRoute(std::uint32_t ipv4, std::uint16_t port)
{
    const TickType_t now = xTaskGetTickCount();
    if (m_hasRoute && m_route.toIpv4 == ipv4 && m_route.toPort == port &&
        now - m_routeReadAt < ROUTE_PERIOD)
    {
        return true;
    }
    m_route = {.toIpv4 = ipv4, .toPort = port, .fromPort = m_dataPort};
    // The tables are read in the task of lwIP, which writes them.
    m_hasRoute = esp_netif_tcpip_exec(&completeRoute, &m_route) == ESP_OK;
    m_routeReadAt = now;
    return m_hasRoute;
}

bool EspUdpLink::sendFrame(std::span<const std::uint8_t> block)
{
    const std::span<std::uint8_t> frame =
        std::span{m_frame}.subspan(FRAME_AT, udpframe::HEADER_SIZE + block.size());
    const std::span<std::uint8_t> payload = frame.subspan(udpframe::HEADER_SIZE);
    std::memcpy(payload.data(), block.data(), block.size());
    // Its checksum is that of the copy, which is on a word: read four bytes at a time.
    udpframe::encodeHeader(m_route, payload, frame.first<udpframe::HEADER_SIZE>());
    // The driver copies the Wi-Fi frame before it returns.
    return esp_wifi_internal_tx(WIFI_IF_STA,
                                frame.data(),
                                static_cast<std::uint16_t>(frame.size())) == ESP_OK;
}

EspUdpLink::Sent EspUdpLink::sendHeld()
{
    const Neighbour to = m_held.destination();
    const Sent sent{.frames = m_held.frames(),
                    .reason = sendTo(static_cast<std::uint32_t>(to >> PORT_BITS),
                                     static_cast<std::uint16_t>(to & PORT_MASK),
                                     m_held.bytes())};
    if (sent.reason != 0)
    {
        // Each was answered OK by send(): the next flush() tells they are lost.
        m_refused += sent.frames;
    }
    m_held.clear();
    return sent;
}

void EspUdpLink::report(const Sent &sent)
{
    if (sent.frames == 0)
    {
        return;
    }
    if (sent.reason == 0)
    {
        m_sendFailing.store(false);
        return;
    }
    if (!m_sendFailing.exchange(true))
    {
        m_logger.warning() << "a datagram was not sent: " << std::strerror(sent.reason);
    }
}

TransportCounters EspUdpLink::counters() const
{
    return {.droppedOversize = m_droppedOversize.load(),
            .droppedMalformed = m_droppedMalformed.load()};
}

std::uint32_t EspUdpLink::minimumFreeStackBytes() const
{
    const TaskHandle_t task = m_task.load();
    if (task == nullptr)
    {
        return 0;
    }
    return static_cast<std::uint32_t>(uxTaskGetStackHighWaterMark(task));
}

void EspUdpLink::TaskEntry(void *link)
{
    static_cast<EspUdpLink *>(link)->run();
}

void EspUdpLink::run()
{
    for (;;)
    {
        // Parked between a stop() and the next start().
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        serve();
        xSemaphoreGive(m_end);
    }
}

void EspUdpLink::serve()
{
    // Open until the task gives m_end: stop() closes them after.
    xSemaphoreTake(m_socketsMutex, portMAX_DELAY);
    const std::array<int, 2> sockets{m_discoverySocket, m_dataSocket};
    xSemaphoreGive(m_socketsMutex);
    const int highest = std::max(sockets[0], sockets[1]);
    while (m_serving.load())
    {
        fd_set ready;
        FD_ZERO(&ready);
        for (const int socket : sockets)
        {
            FD_SET(socket, &ready);
        }
        // lwip_select(), not the select() of the VFS of ESP-IDF, which allocates at each call.
        timeval wait{.tv_sec = 0, .tv_usec = SELECT_WAIT_US};
        const int count = ::lwip_select(highest + 1, &ready, nullptr, nullptr, &wait);
        if (count < 0)
        {
            const int reason = errno;
            if (!m_receiveFailing)
            {
                m_receiveFailing = true;
                m_logger.warning() << "the sockets were not waited on: " << std::strerror(reason);
            }
            vTaskDelay(FAILURE_PAUSE);
            continue;
        }
        for (const int socket : sockets)
        {
            if (count > 0 && FD_ISSET(socket, &ready))
            {
                receive(socket);
            }
        }
    }
}

void EspUdpLink::receive(int socket)
{
    sockaddr_in from{};
    socklen_t fromLength = sizeof(from);
    // lwIP returns the bytes copied: one more than the largest tells a datagram longer.
    const ssize_t received = ::recvfrom(socket,
                                        m_receiveBuffer.data(),
                                        m_receiveBuffer.size(),
                                        MSG_DONTWAIT,
                                        generic(from),
                                        &fromLength);
    if (received < 0)
    {
        const int reason = errno;
        if (reason == EAGAIN || reason == EWOULDBLOCK)
        {
            return;
        }
        if (!m_receiveFailing)
        {
            m_receiveFailing = true;
            m_logger.warning() << "a datagram was not received: " << std::strerror(reason);
        }
        vTaskDelay(FAILURE_PAUSE);
        return;
    }
    m_receiveFailing = false;
    const auto size = static_cast<std::size_t>(received);
    if (size > UDP_DATAGRAM_SIZE)
    {
        m_droppedOversize.fetch_add(1);
        if (logsTheDrop(m_oversizeLogged, m_lastOversizeLog))
        {
            m_logger.warning() << "a datagram is dropped: longer than " << UDP_DATAGRAM_SIZE
                               << " bytes";
        }
        return;
    }
    const Neighbour sender =
        NeighbourOf(hostAddress(from.sin_addr.s_addr), hostPort(from.sin_port));
    const std::span<const std::uint8_t> datagram =
        std::span<const std::uint8_t>(m_receiveBuffer).first(size);
    if (codec::isOfBulkLane(datagram))
    {
        framing::giveBulkDatagram(m_bulkListener.load(std::memory_order_acquire), sender, datagram);
        return;
    }
    // The whole datagram is checked before its first frame is given: a damaged one gives none.
    const framing::CutResult cut =
        framing::cutDatagram(datagram, [this, sender](std::span<const std::uint8_t> frame) {
            if (m_listener != nullptr)
            {
                m_listener->onFrame(sender, frame);
            }
        });
    if (cut != framing::CutResult::OK)
    {
        m_droppedMalformed.fetch_add(1);
        if (logsTheDrop(m_malformedLogged, m_lastMalformedLog))
        {
            if (cut == framing::CutResult::WRONG_FORMAT)
            {
                m_logger.warning()
                    << "a datagram of " << size << " bytes is dropped: its format byte is "
                    << static_cast<unsigned>(m_receiveBuffer[0]) << ", not "
                    << static_cast<unsigned>(framing::DATAGRAM_FORMAT);
            }
            else
            {
                m_logger.warning()
                    << "a datagram of " << size << " bytes is dropped: its frames do not cut";
            }
        }
    }
}

} // namespace quadrille::datalink
