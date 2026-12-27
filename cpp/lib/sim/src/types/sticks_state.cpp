#include "sim/types/sticks_state.hpp"

#include <algorithm>
#include <array>
#include <optional>
#include <string_view>

namespace quadrille::sim
{

std::string_view sticksStateName(SticksState state)
{
    switch (state)
    {
        case SticksState::NO_RADIO:
            return "no radio";
        case SticksState::LOST:
            return "lost";
        case SticksState::RECEIVING:
            return "receiving";
        case SticksState::PAUSED:
            return "paused";
        case SticksState::NO_DRONE:
            return "no drone";
    }
    return "unknown";
}

std::optional<SticksState> sticksStateOf(std::string_view name)
{
    constexpr std::array STATES{SticksState::NO_RADIO,
                                SticksState::LOST,
                                SticksState::RECEIVING,
                                SticksState::PAUSED,
                                SticksState::NO_DRONE};
    const auto *const found = std::ranges::find(STATES, name, sticksStateName);
    return found == STATES.end() ? std::nullopt : std::optional{*found};
}

} // namespace quadrille::sim
