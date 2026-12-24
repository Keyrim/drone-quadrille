#include "motor_places.hpp"

#include "esc/models/esc_commands.hpp"
#include "motor/models/motor_thrusts.hpp"

#include <gtest/gtest.h>

#include <array>
#include <cstddef>
#include <string_view>

namespace quadrille::motor
{

namespace
{

    /** Expect a level on one name alone to give the thrusts of one field alone */
    void expectAlone(std::string_view name, const MotorThrusts &expected)
    {
        SCOPED_TRACE(name);
        std::array<float, esc::ESC_OUTPUTS> levels{};
        std::size_t named = 0;
        for (std::size_t place = 0; place < PLACES.size(); ++place)
        {
            if (PLACES.at(place) == name)
            {
                levels.at(place) = 1.0F;
                ++named;
            }
        }
        ASSERT_EQ(named, 1U);

        const MotorThrusts thrusts = thrustsOf(levels);
        EXPECT_EQ(thrusts.frontRight, expected.frontRight);
        EXPECT_EQ(thrusts.rearLeft, expected.rearLeft);
        EXPECT_EQ(thrusts.frontLeft, expected.frontLeft);
        EXPECT_EQ(thrusts.rearRight, expected.rearRight);
    }

} // namespace

TEST(MotorPlacesTest, EachNameIsThatOfItsField)
{
    expectAlone("front right", {.frontRight = 1.0F});
    expectAlone("rear left", {.rearLeft = 1.0F});
    expectAlone("front left", {.frontLeft = 1.0F});
    expectAlone("rear right", {.rearRight = 1.0F});
}

} // namespace quadrille::motor
