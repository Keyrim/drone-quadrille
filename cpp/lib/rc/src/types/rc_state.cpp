#include "rc/types/rc_state.hpp"

#include <string_view>

namespace quadrille::rc
{

std::string_view rcStateName(RcState state)
{
    switch (state)
    {
        case RcState::STARTING:
            return "starting";
        case RcState::RECEIVING:
            return "receiving";
        case RcState::LOST:
            return "lost";
    }
    return "unknown";
}

} // namespace quadrille::rc
