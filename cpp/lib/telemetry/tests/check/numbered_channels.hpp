#pragma once

#include "telemetry/models/channel_spec.hpp"

#include <array>
#include <cstddef>

namespace quadrille::telemetry
{

/**
 * @brief Make N names of two digits, c00, c01 and so on, at compile time
 * @return The names, to keep in a static constexpr array: the channels point into it
 */
template <std::size_t N>
consteval std::array<std::array<char, 4>, N> numberedNames()
{
    constexpr std::size_t BASE = 10;
    static_assert(N <= BASE * BASE, "a name holds two digits");
    std::array<std::array<char, 4>, N> names{};
    for (std::size_t i = 0; i < N; ++i)
    {
        names.at(i) = {'c',
                       static_cast<char>('0' + (i / BASE)),
                       static_cast<char>('0' + (i % BASE)),
                       '\0'};
    }
    return names;
}

/**
 * @brief Make N channels of no unit and one scale, at compile time
 * @param names Their names, which they point into: an array of static storage
 * @param scale The scale of each
 * @return The channels
 */
template <std::size_t N>
consteval std::array<ChannelSpec, N> numberedChannels(
    const std::array<std::array<char, 4>, N> &names, float scale)
{
    std::array<ChannelSpec, N> channels{};
    for (std::size_t i = 0; i < N; ++i)
    {
        channels.at(i) = {.name = names.at(i).data(), .unit = "", .scale = scale};
    }
    return channels;
}

} // namespace quadrille::telemetry
