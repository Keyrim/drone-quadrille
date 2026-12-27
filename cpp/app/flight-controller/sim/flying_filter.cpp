#include "flying_filter.hpp"

#include <optional>
#include <span>
#include <string_view>

namespace quadrille
{

std::optional<FlyingFilter> flyingFilterOf(std::span<char *const> arguments)
{
    if (arguments.empty())
    {
        return FlyingFilter::SIMPLE;
    }
    if (arguments.size() != 2 || std::string_view(arguments[0]) != "--filter")
    {
        return std::nullopt;
    }
    const std::string_view name(arguments[1]);
    if (name == "simple")
    {
        return FlyingFilter::SIMPLE;
    }
    if (name == "kalman")
    {
        return FlyingFilter::KALMAN;
    }
    return std::nullopt;
}

} // namespace quadrille
