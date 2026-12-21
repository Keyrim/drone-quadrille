#include "cut_link.hpp"

#include "datalink/models/transport_counters.hpp"
#include "datalink/services/abs_link.hpp"
#include "datalink/services/abs_link_listener.hpp"
#include "datalink/types/neighbour.hpp"

#include <cstddef>
#include <cstdint>
#include <span>

namespace quadrille::telemetry
{

CutLink::CutLink(datalink::AbsLink &inner)
    : m_inner(inner)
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

} // namespace quadrille::telemetry
