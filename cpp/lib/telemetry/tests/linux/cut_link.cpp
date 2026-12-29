#include "cut_link.hpp"

#include "datalink/models/transport_counters.hpp"
#include "datalink/services/abs_bulk_link.hpp"
#include "datalink/services/abs_bulk_listener.hpp"
#include "datalink/services/abs_link.hpp"
#include "datalink/services/abs_link_listener.hpp"
#include "datalink/types/neighbour.hpp"

#include <cstddef>
#include <cstdint>
#include <span>

namespace quadrille::telemetry
{

CutLink::CutLink(datalink::AbsLink &inner, datalink::AbsBulkLink &innerBulk)
    : m_inner(inner),
      m_innerBulk(innerBulk)
{
}

void CutLink::setCut(bool cut)
{
    m_cut.store(cut);
}

datalink::AbsLink::StartResult CutLink::start(datalink::AbsLinkListener &listener)
{
    m_listener = &listener; // before the inner link, which may call onFrame() at once
    return m_inner.start(*this);
}

void CutLink::stop()
{
    m_inner.stop();
}

void CutLink::receivePending()
{
    m_inner.receivePending();
}

datalink::AbsLink::SendResult CutLink::send(datalink::Neighbour to,
                                            std::span<const std::uint8_t> block)
{
    if (m_cut.load())
    {
        return SendResult::OK;
    }
    return m_inner.send(to, block);
}

datalink::AbsLink::SendResult CutLink::broadcast(std::span<const std::uint8_t> block)
{
    if (m_cut.load())
    {
        return SendResult::OK;
    }
    return m_inner.broadcast(block);
}

std::size_t CutLink::flush()
{
    return m_inner.flush();
}

datalink::TransportCounters CutLink::counters() const
{
    return m_inner.counters();
}

void CutLink::onFrame(datalink::Neighbour from, std::span<const std::uint8_t> frame)
{
    if (!m_cut.load())
    {
        m_listener->onFrame(from, frame);
    }
}

void CutLink::onReceiveDue()
{
    // Even while cut: the blocks it asks to give are dropped by onFrame().
    m_listener->onReceiveDue();
}

void CutLink::setBulkListener(datalink::AbsBulkListener *listener)
{
    m_bulkListener.store(listener); // before the inner link, which may call it at once
    m_innerBulk.setBulkListener(listener == nullptr ? nullptr : this);
}

datalink::AbsLink::SendResult CutLink::sendBulk(datalink::Neighbour to,
                                                std::span<const std::uint8_t> block)
{
    return m_cut.load() ? SendResult::OK : m_innerBulk.sendBulk(to, block);
}

datalink::AbsLink::SendResult CutLink::sendBulkAck(datalink::Neighbour to,
                                                   std::span<const std::uint8_t> ack)
{
    return m_cut.load() ? SendResult::OK : m_innerBulk.sendBulkAck(to, ack);
}

std::span<std::uint8_t> CutLink::onBulkHeader(datalink::Neighbour from,
                                              std::span<const std::uint8_t> header)
{
    datalink::AbsBulkListener *const listener = m_bulkListener.load();
    return m_cut.load() || listener == nullptr ? std::span<std::uint8_t>{}
                                               : listener->onBulkHeader(from, header);
}

void CutLink::onBulkPayload()
{
    if (datalink::AbsBulkListener *const listener = m_bulkListener.load(); listener != nullptr)
    {
        listener->onBulkPayload();
    }
}

void CutLink::onBulkAck(datalink::Neighbour from, std::span<const std::uint8_t> ack)
{
    if (datalink::AbsBulkListener *const listener = m_bulkListener.load();
        listener != nullptr && !m_cut.load())
    {
        listener->onBulkAck(from, ack);
    }
}

} // namespace quadrille::telemetry
