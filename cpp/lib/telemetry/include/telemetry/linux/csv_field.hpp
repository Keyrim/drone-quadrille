#pragma once

#include <string>
#include <string_view>

namespace quadrille::telemetry
{

/**
 * @brief Escape a field of a CSV line, as RFC 4180 asks
 * @param value The text of the field
 * @return The text as it is, or, when it holds a comma, a double quote or a line break, the text
 *         between double quotes, each double quote in it doubled
 */
[[nodiscard]] std::string csvField(std::string_view value);

} // namespace quadrille::telemetry
