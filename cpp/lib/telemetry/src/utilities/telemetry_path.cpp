#include "telemetry/utilities/telemetry_path.hpp"

#include "telemetry/constants/telemetry_constants.hpp"

#include <algorithm>
#include <cstddef>
#include <string_view>

namespace quadrille::telemetry
{

namespace
{

    constexpr std::string_view ROOT_PATH = "root";
    constexpr char SEPARATOR = '.';

    bool isNameCharacter(char character)
    {
        return (character >= 'a' && character <= 'z') || (character >= '0' && character <= '9') ||
               character == '_' || character == '-';
    }

} // namespace

bool isValidName(std::string_view name)
{
    if (name.empty() || name.size() > PATH_SIZE)
    {
        return false;
    }
    return std::ranges::all_of(name, isNameCharacter);
}

bool isValidPath(std::string_view path)
{
    if (path == ROOT_PATH)
    {
        return true;
    }
    if (path.size() > PATH_SIZE)
    {
        return false;
    }
    while (true)
    {
        const std::size_t end = path.find(SEPARATOR);
        if (!isValidName(path.substr(0, end)))
        {
            return false;
        }
        if (end == std::string_view::npos)
        {
            return true;
        }
        path.remove_prefix(end + 1);
    }
}

bool pathFollows(std::string_view nodePath, std::string_view entryPath)
{
    if (entryPath == ROOT_PATH || nodePath == entryPath)
    {
        return true;
    }
    return nodePath.size() > entryPath.size() && nodePath.starts_with(entryPath) &&
           nodePath[entryPath.size()] == SEPARATOR;
}

} // namespace quadrille::telemetry
