#include "datalink/services/service_list.hpp"

#include "datalink/models/service_link.hpp"
#include "datalink/services/abs_datalink_service.hpp"
#include "datalink/types/node_id.hpp"
#include "datalink/types/node_type.hpp"
#include "time/types/clocks.hpp"

#include <cstdint>
#include <span>

namespace quadrille::datalink
{

ServiceList::LinkResult ServiceList::link(ServiceLink &link)
{
    ServiceLink **end = &m_first;
    while (*end != nullptr)
    {
        if ((*end)->claim == link.claim)
        {
            return LinkResult::CLAIMED;
        }
        end = &(*end)->next;
    }
    link.next = nullptr;
    *end = &link;
    return LinkResult::OK;
}

void ServiceList::unlink(ServiceLink &link)
{
    ServiceLink **place = &m_first;
    while (*place != nullptr && *place != &link)
    {
        place = &(*place)->next;
    }
    if (*place != nullptr)
    {
        // Its next is kept: a walk at this service goes on to the next one.
        *place = link.next;
    }
}

bool ServiceList::offer(NodeId source,
                        std::uint32_t messageId,
                        std::span<const std::uint8_t> payload,
                        time::TimePoint<time::SystemClock> now)
{
    for (const ServiceLink *link = m_first; link != nullptr; link = link->next)
    {
        if (link->service->onMessage(source, messageId, payload, now))
        {
            return true;
        }
    }
    return false;
}

void ServiceList::tellAppeared(NodeId node, NodeType type)
{
    for (const ServiceLink *link = m_first; link != nullptr; link = link->next)
    {
        link->service->onNodeAppeared(node, type);
    }
}

void ServiceList::tellLost(NodeId node, NodeType type)
{
    for (const ServiceLink *link = m_first; link != nullptr; link = link->next)
    {
        link->service->onNodeLost(node, type);
    }
}

void ServiceList::tellForgotten(NodeId node)
{
    for (const ServiceLink *link = m_first; link != nullptr; link = link->next)
    {
        link->service->onNodeForgotten(node);
    }
}

void ServiceList::process(time::TimePoint<time::SystemClock> now)
{
    for (const ServiceLink *link = m_first; link != nullptr; link = link->next)
    {
        link->service->process(now);
    }
}

} // namespace quadrille::datalink
