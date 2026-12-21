#include "telemetry/linux/telemetry_yaml.hpp"

#include "telemetry/constants/telemetry_constants.hpp"
#include "telemetry/linux/ground_config.hpp"
#include "telemetry/utilities/telemetry_path.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <charconv>
#include <cstdint>
#include <exception>
#include <memory>
#include <string>
#include <string_view>
#include <system_error>
#include <utility>

namespace quadrille::telemetry
{

namespace
{

    /** @brief Read a rate: digits only, a whole number of Hz from 0 to MAX_RATE_HZ */
    bool parseRate(const std::string &text, std::uint16_t &hz)
    {
        std::uint32_t value = 0;
        const char *const end = std::to_address(text.end());
        const std::from_chars_result result = std::from_chars(text.data(), end, value);
        if (text.empty() || result.ec != std::errc{} || result.ptr != end || text.front() == '-' ||
            text.front() == '+' || value > MAX_RATE_HZ)
        {
            return false;
        }
        hz = static_cast<std::uint16_t>(value);
        return true;
    }

    /** @brief Tell where a node of the text is */
    std::string where(const YAML::Node &node)
    {
        return "line " + std::to_string(node.Mark().line + 1);
    }

    /** @brief Read the entries of a map; the calls to yaml-cpp throw */
    YamlResult readEntries(const YAML::Node &map, GroundConfig &config, std::string &error)
    {
        for (const auto &pair : map)
        {
            const YAML::Node &key = pair.first;
            const YAML::Node &value = pair.second;
            const std::string path = key.IsScalar() ? key.Scalar() : std::string{};
            if (!key.IsScalar() || !isValidPath(path))
            {
                error = where(key) + ": not a valid path: '" + path + "'";
                return YamlResult::BAD_PATH;
            }
            std::uint16_t hz = 0;
            if (!value.IsScalar() || !parseRate(value.Scalar(), hz))
            {
                error = where(key) + ": the rate of '" + path +
                        "' is not a whole number of Hz from 0 to " + std::to_string(MAX_RATE_HZ);
                return YamlResult::BAD_RATE;
            }
            if (std::ranges::any_of(config.entries, [&path](const GroundConfigEntry &entry) {
                    return entry.path == path;
                }))
            {
                error = where(key) + ": '" + path + "' is written twice";
                return YamlResult::TWICE;
            }
            if (config.entries.size() >= MAX_CONFIG_ENTRIES)
            {
                error =
                    where(key) + ": more than " + std::to_string(MAX_CONFIG_ENTRIES) + " entries";
                return YamlResult::TOO_MANY;
            }
            config.entries.push_back({.path = path, .hz = hz});
        }
        return YamlResult::OK;
    }

} // namespace

YamlResult parseTelemetryYaml(std::string_view text, GroundConfig &config, std::string &error)
{
    GroundConfig parsed;
    // yaml-cpp throws on a text that is not YAML, and on a node read as another type (CPP-5).
    try
    {
        const YAML::Node document = YAML::Load(std::string{text});
        if (!document.IsNull())
        {
            if (!document.IsMap())
            {
                error = where(document) + ": the file is not a map of paths to rates";
                return YamlResult::NOT_A_MAP;
            }
            const YamlResult result = readEntries(document, parsed, error);
            if (result != YamlResult::OK)
            {
                return result;
            }
        }
    }
    catch (const std::exception &exception)
    {
        error = std::string{"not YAML: "} + exception.what();
        return YamlResult::NOT_YAML;
    }
    config = std::move(parsed);
    return YamlResult::OK;
}

} // namespace quadrille::telemetry
