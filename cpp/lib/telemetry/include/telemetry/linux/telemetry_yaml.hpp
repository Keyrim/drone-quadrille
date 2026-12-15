#pragma once

#include "telemetry/linux/ground_config.hpp"

#include <cstdint>
#include <string>
#include <string_view>

namespace quadrille::telemetry
{

/** @brief Why a text is not a configuration */
enum class YamlResult : std::uint8_t
{
    OK,        ///< A configuration
    NOT_YAML,  ///< Not YAML
    NOT_A_MAP, ///< YAML, but neither a map nor empty
    BAD_PATH,  ///< A key is not a valid path (isValidPath())
    BAD_RATE,  ///< A value is not a whole number of Hz, from 0 to MAX_RATE_HZ
    TOO_MANY,  ///< More than MAX_CONFIG_ENTRIES entries
    TWICE      ///< A path is written twice
};

/**
 * @brief Read the configuration out of the text of the YAML file
 * @note A map of path to a whole number of Hz, 0 to MAX_RATE_HZ. An empty document, or one of
 *       comments, gives no entry. The calls to yaml-cpp, which throws, are caught here.
 * @param text The text of the file
 * @param config Set to the entries, in the order of the text, on OK; left as it is otherwise
 * @param error Set to what is wrong and where, for the log, when the result is not OK
 * @return OK, or why the text is refused
 */
[[nodiscard]] YamlResult parseTelemetryYaml(std::string_view text,
                                            GroundConfig &config,
                                            std::string &error);

} // namespace quadrille::telemetry
