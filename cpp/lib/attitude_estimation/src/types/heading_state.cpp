#include "attitude_estimation/types/heading_state.hpp"

#include <string_view>

namespace quadrille::attitude_estimation
{

std::string_view headingStateName(HeadingState state)
{
    switch (state)
    {
        case HeadingState::DRIFTING:
            return "drifting";
        case HeadingState::CORRECTED:
            return "corrected";
    }
    return "unknown";
}

} // namespace quadrille::attitude_estimation
