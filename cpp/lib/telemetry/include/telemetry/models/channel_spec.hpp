#pragma once

namespace quadrille::telemetry
{

/** @brief A channel of a group, declared by the component that makes the group */
struct ChannelSpec
{
    const char *name{}; ///< The name of the channel, a string literal: kept, not copied
    const char *unit{}; ///< The unit of the channel, a string literal: kept; may be empty
    float scale{};      ///< The value of one count; finite and positive
    float offset{0.0F}; ///< The value of the count 0; finite
};

} // namespace quadrille::telemetry
