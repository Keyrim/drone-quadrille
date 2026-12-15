#include "telemetry/services/telemetry_node.hpp"

#include "telemetry/constants/telemetry_constants.hpp"
#include "telemetry/models/channel_spec.hpp"
#include "telemetry/services/telemetry_group.hpp"
#include "telemetry/services/telemetry_tree.hpp"
#include "telemetry/utilities/telemetry_path.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string_view>

namespace quadrille::telemetry
{

namespace
{

    constexpr char SEPARATOR = '.';

    std::string_view viewOf(const char *text)
    {
        return text == nullptr ? std::string_view{} : std::string_view{text};
    }

} // namespace

TelemetryNode::TelemetryNode(TelemetryTree &tree, const TelemetryNode *parent, const char *name)
    : m_tree(tree),
      m_parent(parent),
      m_name(name),
      m_next(tree.m_firstNode)
{
    tree.m_firstNode = this;
}

TelemetryNode::~TelemetryNode()
{
    TelemetryNode **link = &m_tree.m_firstNode;
    while (*link != nullptr && *link != this)
    {
        link = &(*link)->m_next;
    }
    if (*link == this)
    {
        *link = m_next;
    }
}

TelemetryNode TelemetryNode::createNode(const char *name)
{
    return TelemetryNode{m_tree, this, name};
}

TelemetryGroup TelemetryNode::createGroup(const char *name,
                                          std::uint16_t naturalHz,
                                          std::span<const ChannelSpec> channels)
{
    return TelemetryGroup{*this, name, naturalHz, channels};
}

const char *TelemetryNode::name() const
{
    return m_name;
}

const TelemetryNode *TelemetryNode::parent() const
{
    return m_parent;
}

std::string_view TelemetryNode::path(std::span<char, PATH_SIZE + 1> buffer) const
{
    if (m_parent == nullptr)
    {
        return viewOf(m_name);
    }

    // The length first, from the node up to the child of the root, then the names written from
    // the end of the path.
    std::size_t length = 0;
    for (const TelemetryNode *node = this; node->m_parent != nullptr; node = node->m_parent)
    {
        length += viewOf(node->m_name).size() + (node == this ? 0 : 1);
        if (length > PATH_SIZE)
        {
            return {};
        }
    }

    std::size_t end = length;
    for (const TelemetryNode *node = this; node->m_parent != nullptr; node = node->m_parent)
    {
        const std::string_view name = viewOf(node->m_name);
        end -= name.size();
        std::ranges::copy(name, buffer.begin() + static_cast<std::ptrdiff_t>(end));
        if (node->m_parent->m_parent != nullptr)
        {
            --end;
            buffer[end] = SEPARATOR;
        }
    }
    return std::string_view{buffer.data(), length};
}

bool TelemetryNode::hasValidNames() const
{
    for (const TelemetryNode *node = this; node->m_parent != nullptr; node = node->m_parent)
    {
        if (!isValidName(viewOf(node->m_name)))
        {
            return false;
        }
    }
    return true;
}

} // namespace quadrille::telemetry
