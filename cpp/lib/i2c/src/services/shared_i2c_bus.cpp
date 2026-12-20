#include "i2c/services/shared_i2c_bus.hpp"

#include "i2c/models/i2c_transfer.hpp"
#include "i2c/services/abs_i2c_bus.hpp"
#include "i2c/services/abs_i2c_listener.hpp"
#include "i2c/types/transfer_result.hpp"

#include <act_os/critical_section.hpp>

#include <cstddef>
#include <mutex>
#include <optional>

namespace quadrille::i2c
{

SharedI2cBus::SharedI2cBus(AbsI2cBus &bus, act::os::CriticalSection &guard)
    : m_bus(bus),
      m_guard(guard)
{
}

std::optional<std::size_t> SharedI2cBus::attach()
{
    const std::lock_guard lock{m_guard};
    if (m_ports >= MAX_PORTS)
    {
        return std::nullopt;
    }
    return m_ports++;
}

AbsI2cBus::StartResult SharedI2cBus::start(std::size_t port,
                                           const I2cTransfer &transfer,
                                           AbsI2cListener &listener)
{
    {
        const std::lock_guard lock{m_guard};
        const bool held = m_holder != Holder::NONE && m_holderPort == port;
        if (held || m_slots[port].waits)
        {
            return AbsI2cBus::StartResult::BUSY;
        }
        m_slots[port] =
            Slot{.transfer = transfer, .listener = &listener, .waits = m_holder != Holder::NONE};
        if (m_holder != Holder::NONE)
        {
            return AbsI2cBus::StartResult::OK;
        }
        m_holder = Holder::TRANSFER;
        m_holderPort = port;
        // Started inside the section, so that no abort() of this port comes between the hold and
        // the start. The end may come before start() returns: the state is set.
        if (m_bus.start(transfer, *this) == AbsI2cBus::StartResult::OK)
        {
            return AbsI2cBus::StartResult::OK;
        }
        m_holder = Holder::NONE;
    }
    startWaiting();
    return AbsI2cBus::StartResult::BUSY;
}

void SharedI2cBus::onTransferDone(TransferResult result)
{
    AbsI2cListener *listener = nullptr;
    {
        const std::lock_guard lock{m_guard};
        if (m_holder != Holder::TRANSFER)
        {
            // The end of a transfer that is being aborted.
            return;
        }
        listener = m_slots[m_holderPort].listener;
        m_holder = Holder::NONE;
    }
    // It may start the next transfer of its port: the bus is free.
    listener->onTransferDone(result);
    startWaiting();
}

void SharedI2cBus::startWaiting()
{
    while (true)
    {
        Slot slot;
        {
            const std::lock_guard lock{m_guard};
            if (m_holder != Holder::NONE)
            {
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
                return;
            }
            m_slots[next].waits = false;
            m_holder = Holder::TRANSFER;
            m_holderPort = next;
            slot = m_slots[next];
            // Started inside the section, as in start().
            if (m_bus.start(slot.transfer, *this) == AbsI2cBus::StartResult::OK)
            {
                return;
            }
            m_holder = Holder::NONE;
        }
        slot.listener->onTransferDone(TransferResult::BUS_ERROR);
    }
}

void SharedI2cBus::abort(std::size_t port)
{
    {
        const std::lock_guard lock{m_guard};
        if (m_slots[port].waits)
        {
            m_slots[port].waits = false;
            return;
        }
        if (m_holder != Holder::TRANSFER || m_holderPort != port)
        {
            return;
        }
        m_holder = Holder::ABORTING;
    }
    // An end told meanwhile is dropped by onTransferDone().
    m_bus.abort();
    {
        const std::lock_guard lock{m_guard};
        m_holder = Holder::NONE;
    }
    startWaiting();
}

AbsI2cBus::RecoverResult SharedI2cBus::recover(std::size_t port)
{
    abort(port);
    {
        const std::lock_guard lock{m_guard};
        if (m_holder != Holder::NONE)
        {
            // The bus serves another port.
            return AbsI2cBus::RecoverResult::OK;
        }
        m_holder = Holder::RECOVERING;
        m_holderPort = port;
    }
    const AbsI2cBus::RecoverResult result = m_bus.recover();
    {
        const std::lock_guard lock{m_guard};
        m_holder = Holder::NONE;
    }
    startWaiting();
    return result;
}

} // namespace quadrille::i2c
