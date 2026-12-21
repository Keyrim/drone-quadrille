#include "telemetry/linux/csv_field.hpp"

#include <string>
#include <string_view>

namespace quadrille::telemetry
{

std::string csvField(std::string_view value)
{
    if (value.find_first_of(",\"\r\n") == std::string_view::npos)
    {
        return std::string{value};
    }
    std::string field = "\"";
    for (const char character : value)
    {
        field += character;
        if (character == '"')
        {
            field += '"';
        }
    }
    field += '"';
    return field;
}

} // namespace quadrille::telemetry
