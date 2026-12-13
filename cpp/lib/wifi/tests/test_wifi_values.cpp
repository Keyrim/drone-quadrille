// The header of the Wi-Fi values, made by quadrille_wifi_values() from the values that
// lib/wifi/CMakeLists.txt sets for this test only: a quote, a backslash, a semicolon and spaces
// reach the program as they are written.

#include "wifi/wifi_values.hpp"

#include <gtest/gtest.h>

namespace quadrille::wifi
{
namespace
{

    TEST(WifiValues, AnyCharacterSurvives)
    {
        EXPECT_EQ(WIFI_SSID, R"(my "net"; \ x)");
        EXPECT_EQ(WIFI_PASSWORD, R"(p@ss "w;rd" \\ end)");
    }

} // namespace
} // namespace quadrille::wifi
