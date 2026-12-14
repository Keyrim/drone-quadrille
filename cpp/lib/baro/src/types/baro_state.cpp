#include "baro/types/baro_state.hpp"

#include <string_view>

namespace quadrille::baro
{

std::string_view baroStateName(BaroState state)
{
    switch (state)
    {
        case BaroState::STARTING:
            return "starting";
        case BaroState::MEASURING:
            return "measuring";
        case BaroState::LOST:
            return "lost";
    }
    return "unknown";
}

} // namespace quadrille::baro
