#include "rc/linux/usb_transfers.hpp"

#include <cstdint>
#include <filesystem>
#include <fstream>
#include <optional>
#include <string_view>
#include <system_error>

namespace quadrille::rc
{

namespace
{

    /** @brief The file of a USB device in which Linux counts its transfers */
    constexpr std::string_view COUNT_FILE = "urbnum";

} // namespace

std::filesystem::path transfersFileOf(const std::filesystem::path &device)
{
    std::error_code error;
    std::filesystem::path folder = std::filesystem::canonical(device, error);
    // The root is its own parent, and has no parent path to go to.
    while (!error && folder.has_relative_path())
    {
        std::filesystem::path file = folder / COUNT_FILE;
        if (std::filesystem::exists(file, error))
        {
            return file;
        }
        folder = folder.parent_path();
    }
    return {};
}

std::optional<std::uint32_t> transfersIn(const std::filesystem::path &file)
{
    std::ifstream stream{file};
    std::uint32_t transfers = 0;
    if (!(stream >> transfers))
    {
        return std::nullopt;
    }
    return transfers;
}

} // namespace quadrille::rc
