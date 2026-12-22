#include "attitude/types/attitude_state.hpp"

#include <string_view>

namespace quadrille::attitude
{

std::string_view attitudeStateName(AttitudeState state)
{
    switch (state)
    {
        case AttitudeState::STARTING:
            return "starting";
        case AttitudeState::READY:
            return "ready";
        case AttitudeState::LOST:
            return "lost";
    }
    return "unknown";
}

} // namespace quadrille::attitude
