#include "datalink/esp32c3/esp_udp_link.hpp"

#include "datalink/constants/datalink_constants.hpp"
#include "datalink/models/transport_counters.hpp"
#include "datalink/services/abs_link.hpp"
#include "datalink/services/abs_link_listener.hpp"
#include "datalink/types/neighbour.hpp"
#include "diag/services/diag_manager.hpp"

#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/task.h>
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

    /** @brief The shortest time between two logs of an oversize datagram, so that a flood of them
     *         does not flood the logs */
    constexpr TickType_t OVERSIZE_LOG_PERIOD = pdMS_TO_TICKS(1000);

    /** @brief The address a broadcast goes to: the one interface of the module */
    constexpr std::uint32_t BROADCAST_ADDRESS = 0xFFFFFFFF;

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

} // namespace

EspUdpLink::EspUdpLink(diag::DiagManager &diag, std::uint16_t discoveryPort)
    : m_logger(diag.createLogger("udp")),
      m_discoveryPort(discoveryPort),
      m_socketsMutex(xSemaphoreCreateMutexStatic(&m_socketsMutexBuffer)),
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
    m_droppedOversize.store(0);
    m_sendFailing.store(false);
    m_discoveryRefusing.store(false);
    m_broadcastFailing.store(false);
    xSemaphoreTake(m_socketsMutex, portMAX_DELAY);
    m_discoverySocket = discovery;
    m_dataSocket = data;
    m_dataPort = port;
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

AbsLink::SendResult EspUdpLink::send(Neighbour to, std::span<const std::uint8_t> block)
{
    if (block.size() > BLOCK_SIZE)
    {
        m_logger.error() << "a block of " << block.size() << " bytes is longer than a block";
        return SendResult::FAILED;
    }
    const auto port = static_cast<std::uint16_t>(to & PORT_MASK);
    if (port == m_discoveryPort)
    {
        // In unicast, one socket of the machine only would get it, not each link of the machine.
        if (!m_discoveryRefusing.exchange(true))
        {
            m_logger.warning() << "a block to the port of the discovery, " << port
                               << ", is refused";
        }
        return SendResult::FAILED;
    }
    m_discoveryRefusing.store(false);
    const int reason = sendTo(static_cast<std::uint32_t>(to >> PORT_BITS), port, block);
    if (reason == 0)
    {
        m_sendFailing.store(false);
        return SendResult::OK;
    }
    if (!m_sendFailing.exchange(true))
    {
        m_logger.warning() << "a block was not sent: " << std::strerror(reason);
    }
    return SendResult::FAILED;
}

AbsLink::SendResult EspUdpLink::broadcast(std::span<const std::uint8_t> block)
{
    if (block.size() > BLOCK_SIZE)
    {
        m_logger.error() << "a broadcast of " << block.size() << " bytes is longer than a block";
        return SendResult::FAILED;
    }
    // One address: a broadcast is taken or refused as a whole.
    const int reason = sendTo(BROADCAST_ADDRESS, m_discoveryPort, block);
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

int EspUdpLink::sendTo(std::uint32_t ipv4, std::uint16_t port, std::span<const std::uint8_t> block)
{
    sockaddr_in address = socketAddress(ipv4, port);
    int reason = 0;
    xSemaphoreTake(m_socketsMutex, portMAX_DELAY);
    if (!m_started)
    {
        reason = ENOTCONN;
    }
    else if (::sendto(m_dataSocket,
                      block.data(),
                      block.size(),
                      MSG_DONTWAIT,
                      generic(address),
                      sizeof(address)) < 0)
    {
        reason = errno;
    }
    // Released before the caller logs: a log may come back into the link.
    xSemaphoreGive(m_socketsMutex);
    return reason;
}

std::size_t EspUdpLink::flush()
{
    return 0;
}

TransportCounters EspUdpLink::counters() const
{
    return {.droppedOversize = m_droppedOversize.load()};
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
    // lwIP returns the bytes copied: one more than a block tells a datagram longer than one.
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
    if (size > BLOCK_SIZE)
    {
        m_droppedOversize.fetch_add(1);
        const TickType_t now = xTaskGetTickCount();
        if (!m_oversizeLogged || now - m_lastOversizeLog >= OVERSIZE_LOG_PERIOD)
        {
            m_oversizeLogged = true;
            m_lastOversizeLog = now;
            m_logger.warning() << "a datagram of more than " << BLOCK_SIZE
                               << " bytes is dropped: longer than a block";
        }
        return;
    }
    if (m_listener != nullptr)
    {
        m_listener->onFrame(NeighbourOf(hostAddress(from.sin_addr.s_addr), hostPort(from.sin_port)),
                            std::span<const std::uint8_t>(m_receiveBuffer).first(size));
    }
}

} // namespace quadrille::datalink
