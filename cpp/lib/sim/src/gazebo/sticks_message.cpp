#include "gazebo/sticks_message.hpp"

#include "sim/models/sticks.hpp"
#include "sim/types/sticks_state.hpp"

#include <gz/msgs/header.pb.h>
#include <gz/msgs/joy.pb.h>
#include <gz/msgs/time.pb.h>

#include <chrono>
#include <optional>
#include <string>
#include <string_view>

namespace quadrille::sim
{

namespace
{

    /** @brief The key of the state in the header */
    constexpr std::string_view STATE_KEY = "state";

    /** @brief The axes of a message, in their order */
    enum Axis : int
    {
        ROLL,
        PITCH,
        YAW,
        THROTTLE,
        COUNT ///< Not an axis: how many there are
    };

    /** @brief The state that a header holds; none when it holds none that is known */
    std::optional<SticksState> stateIn(const gz::msgs::Header &header)
    {
        for (const auto &data : header.data())
        {
            if (data.key() == STATE_KEY && data.value_size() == 1)
            {
                return sticksStateOf(data.value(0));
            }
        }
        return std::nullopt;
    }

} // namespace

gz::msgs::Joy messageOf(const Sticks &sticks, std::chrono::nanoseconds time)
{
    gz::msgs::Joy message;
    const auto seconds = std::chrono::floor<std::chrono::seconds>(time);
    gz::msgs::Time &stamp = *message.mutable_header()->mutable_stamp();
    stamp.set_sec(seconds.count());
    stamp.set_nsec(static_cast<int>((time - seconds).count()));
    auto &state = *message.mutable_header()->add_data();
    state.set_key(std::string{STATE_KEY});
    state.add_value(std::string{sticksStateName(sticks.state)});
    if (sticks.state == SticksState::RECEIVING)
    {
        message.add_axes(sticks.roll);
        message.add_axes(sticks.pitch);
        message.add_axes(sticks.yaw);
        message.add_axes(sticks.throttle);
    }
    return message;
}

Sticks sticksOf(const gz::msgs::Joy &message)
{
    const SticksState state = stateIn(message.header()).value_or(SticksState::NO_DRONE);
    if (state != SticksState::RECEIVING)
    {
        return {.state = state};
    }
    if (message.axes_size() != Axis::COUNT)
    {
        return {.state = SticksState::NO_DRONE};
    }
    return {.state = state,
            .roll = message.axes(Axis::ROLL),
            .pitch = message.axes(Axis::PITCH),
            .yaw = message.axes(Axis::YAW),
            .throttle = message.axes(Axis::THROTTLE)};
}

} // namespace quadrille::sim
