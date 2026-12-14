#include "i2c/services/shared_i2c_bus.hpp"

#include "i2c/models/i2c_transfer.hpp"
#include "i2c/services/abs_bus_guard.hpp"
#include "i2c/services/abs_i2c_bus.hpp"
#include "i2c/services/abs_i2c_listener.hpp"
#include "i2c/types/transfer_result.hpp"

#include <cstddef>
#include <cstdint>
#include <optional>

namespace quadrille::i2c
{

SharedI2cBus::SharedI2cBus(AbsI2cBus &bus, AbsBusGuard &guard)
    : m_bus(bus),
      m_guard(guard)
{
}

std::optional<std::size_t> SharedI2cBus::attach()
{
    const std::uint32_t previous = m_guard.enter();
    std::optional<std::size_t> index;
    if (m_ports < MAX_PORTS)
    {
        index = m_ports;
        ++m_ports;
    }
    m_guard.exit(previous);
    return index;
}

AbsI2cBus::StartResult SharedI2cBus::start(std::size_t port,
                                           const I2cTransfer &transfer,
                                           AbsI2cListener &listener)
{
    const std::uint32_t previous = m_guard.enter();
    const bool held = m_holder != Holder::NONE && m_holderPort == port;
    if (held || m_slots[port].waits)
    {
        m_guard.exit(previous);
        return AbsI2cBus::StartResult::BUSY;
    }
    m_slots[port] =
        Slot{.transfer = transfer, .listener = &listener, .waits = m_holder != Holder::NONE};
    if (m_holder != Holder::NONE)
    {
        m_guard.exit(previous);
        return AbsI2cBus::StartResult::OK;
    }
    m_holder = Holder::TRANSFER;
    m_holderPort = port;
    // Started inside the section, so that no abort() of this port comes between the hold and the
    // start. The end may come before start() returns: the state is set.
    if (m_bus.start(transfer, *this) == AbsI2cBus::StartResult::OK)
    {
        m_guard.exit(previous);
        return AbsI2cBus::StartResult::OK;
    }
    m_holder = Holder::NONE;
    m_guard.exit(previous);
    startWaiting();
    return AbsI2cBus::StartResult::BUSY;
}

void SharedI2cBus::onTransferDone(TransferResult result)
{
    const std::uint32_t previous = m_guard.enter();
    if (m_holder != Holder::TRANSFER)
    {
        // The end of a transfer that is being aborted.
        m_guard.exit(previous);
        return;
    }
    AbsI2cListener *listener = m_slots[m_holderPort].listener;
    m_holder = Holder::NONE;
    m_guard.exit(previous);
    // It may start the next transfer of its port: the bus is free.
    listener->onTransferDone(result);
    startWaiting();
}

void SharedI2cBus::startWaiting()
{
    while (true)
    {
        const std::uint32_t previous = m_guard.enter();
        if (m_holder != Holder::NONE)
        {
            m_guard.exit(previous);
            return;
        }
        std::size_t next = MAX_PORTS;
        for (std::size_t port = 0; port < MAX_PORTS; ++port)
        {
            if (m_slots[port].waits)
            {
                next = port;
                break;
            }
        }
        if (next == MAX_PORTS)
        {
            m_guard.exit(previous);
            return;
        }
        m_slots[next].waits = false;
        m_holder = Holder::TRANSFER;
        m_holderPort = next;
        const Slot slot = m_slots[next];
        // Started inside the section, as in start().
        if (m_bus.start(slot.transfer, *this) == AbsI2cBus::StartResult::OK)
        {
            m_guard.exit(previous);
            return;
        }
        m_holder = Holder::NONE;
        m_guard.exit(previous);
        slot.listener->onTransferDone(TransferResult::BUS_ERROR);
    }
}

void SharedI2cBus::abort(std::size_t port)
{
    std::uint32_t previous = m_guard.enter();
    if (m_slots[port].waits)
    {
        m_slots[port].waits = false;
        m_guard.exit(previous);
        return;
    }
    if (m_holder != Holder::TRANSFER || m_holderPort != port)
    {
        m_guard.exit(previous);
        return;
    }
    m_holder = Holder::ABORTING;
    m_guard.exit(previous);
    // An end told meanwhile is dropped by onTransferDone().
    m_bus.abort();
    previous = m_guard.enter();
    m_holder = Holder::NONE;
    m_guard.exit(previous);
    startWaiting();
}

AbsI2cBus::RecoverResult SharedI2cBus::recover(std::size_t port)
{
    abort(port);
    std::uint32_t previous = m_guard.enter();
    if (m_holder != Holder::NONE)
    {
        // The bus serves another port.
        m_guard.exit(previous);
        return AbsI2cBus::RecoverResult::OK;
    }
    m_holder = Holder::RECOVERING;
    m_holderPort = port;
    m_guard.exit(previous);
    const AbsI2cBus::RecoverResult result = m_bus.recover();
    previous = m_guard.enter();
    m_holder = Holder::NONE;
    m_guard.exit(previous);
    startWaiting();
    return result;
}

} // namespace quadrille::i2c
