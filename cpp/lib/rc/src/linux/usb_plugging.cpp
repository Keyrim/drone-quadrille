#include "rc/linux/usb_plugging.hpp"

#include <charconv>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <system_error>

namespace quadrille::rc
{

namespace
{

    /** @brief What the name of an input device of /sys starts with, before its number */
    constexpr std::string_view INPUT_DEVICE = "input";

} // namespace

std::optional<std::uint64_t> pluggingOf(const std::filesystem::path &device)
{
    std::error_code error;
    const std::string name = std::filesystem::canonical(device, error).filename().string();
    if (error || !name.starts_with(INPUT_DEVICE))
    {
        return std::nullopt;
    }
    const std::string_view digits = std::string_view{name}.substr(INPUT_DEVICE.size());
    std::uint64_t number = 0;
    const char *const last = std::to_address(digits.end());
    const auto [end, failure] = std::from_chars(std::to_address(digits.begin()), last, number);
    if (failure != std::errc{} || end != last)
    {
        return std::nullopt;
    }
    return number;
}

} // namespace quadrille::rc
