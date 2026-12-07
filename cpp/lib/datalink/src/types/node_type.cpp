#include "datalink/types/node_type.hpp"

#include <string_view>

namespace quadrille::datalink
{

std::string_view nodeTypeName(NodeType type)
{
    switch (type)
    {
        case NodeType::FLIGHT_CONTROLLER:
            return "flight-controller";
        case NodeType::GATEWAY:
            return "gateway";
        case NodeType::BACKEND:
            return "backend";
    }
    return "unknown";
}

} // namespace quadrille::datalink
