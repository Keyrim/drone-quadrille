#pragma once

#include "rc/models/rc_commands.hpp"
#include "rc/models/rc_sticks.hpp"
#include "rc/models/rc_sticks_data.hpp"
#include "rc/models/rc_switches_data.hpp"
#include "rc/services/abs_rc_listener.hpp"
#include "rc_data.hpp"

#include <functional>
#include <optional>
#include <utility>
#include <vector>

namespace quadrille::rc
{

/**
 * @brief A listener of rc for the tests: puts the sticks and the switches of a frame together
 *        again, and keeps every data, in order
 * @note Allocates: on the laptop only.
 */
class RecordingRcListener final : public AbsRcListener
{
  public:
    RecordingRcListener() = default;
    ~RecordingRcListener() = default;
    RecordingRcListener(const RecordingRcListener &) = delete;
    RecordingRcListener(RecordingRcListener &&) = delete;
    RecordingRcListener &operator=(const RecordingRcListener &) = delete;
    RecordingRcListener &operator=(RecordingRcListener &&) = delete;

    void onRcSticks(const RcSticksData &sticks) override
    {
        m_sticks = sticks;
    }

    void onRcSwitches(const RcSwitchesData &switches) override
    {
        RcData told{.state = switches.state, .time = switches.time, .commands = {}, .channels = {}};
        // Once each: a frame told without its sticks has no commands here.
        const std::optional<RcSticksData> frame = std::exchange(m_sticks, std::nullopt);
        if (switches.switches.has_value() && frame.has_value() && frame->time == switches.time)
        {
            const RcSticks &sticks = frame->sticks;
            told.commands = RcCommands{.roll = sticks.roll,
                                       .pitch = sticks.pitch,
                                       .yaw = sticks.yaw,
                                       .throttle = sticks.throttle,
                                       .armed = switches.switches->armed,
                                       .angle = switches.switches->angle};
            told.channels = frame->channels;
        }
        data.push_back(told);
        if (whenTold)
        {
            whenTold();
        }
    }

    std::vector<RcData> data;       ///< The data told, in order
    std::function<void()> whenTold; ///< Run at the end of each frame and of each change, if set

  private:
    std::optional<RcSticksData> m_sticks; ///< Those told, whose switches are not yet
};

} // namespace quadrille::rc
