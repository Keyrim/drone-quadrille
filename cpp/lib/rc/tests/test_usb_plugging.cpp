#include "rc/linux/usb_plugging.hpp"

#include <gtest/gtest.h>

#include <filesystem>
#include <string>

namespace quadrille::rc
{
namespace
{

    /** @brief A tree as the one of /sys: input devices, and the links that lead to them */
    // NOLINTNEXTLINE(readability-identifier-naming): a GoogleTest fixture is abstract until TEST_F
    class UsbPluggingTest : public ::testing::Test
    {
      protected:
        void SetUp() override
        {
            const std::string name =
                ::testing::UnitTest::GetInstance()->current_test_info()->name();
            m_root = std::filesystem::canonical(std::filesystem::temp_directory_path()) /
                     ("quadrille-usb-plugging-" + name);
            std::filesystem::remove_all(m_root);
            std::filesystem::create_directories(m_root);
        }

        void TearDown() override
        {
            std::filesystem::remove_all(m_root);
        }

        /** @brief The link of an event device, which leads to an input device of a name */
        [[nodiscard]] std::filesystem::path linkTo(const std::string &name) const
        {
            const std::filesystem::path device = m_root / "usb3/3-7/3-7:1.0/input" / name;
            std::filesystem::create_directories(device);
            std::filesystem::path link = m_root / ("device-of-" + name);
            std::filesystem::create_directory_symlink(device, link);
            return link;
        }

        std::filesystem::path m_root;
    };

    TEST_F(UsbPluggingTest, TheLinkOfAnEventDeviceGivesItsNumber)
    {
        EXPECT_EQ(pluggingOf(linkTo("input35")), 35U);
        // More than 32 bits hold.
        EXPECT_EQ(pluggingOf(linkTo("input5000000000")), 5'000'000'000U);
    }

    TEST_F(UsbPluggingTest, ALinkGoneOrToAnotherNameGivesNone)
    {
        EXPECT_FALSE(pluggingOf(m_root / "gone").has_value());
        EXPECT_FALSE(pluggingOf(linkTo("input")).has_value());
        EXPECT_FALSE(pluggingOf(linkTo("input3x")).has_value());
        EXPECT_FALSE(pluggingOf(linkTo("mouse3")).has_value());

        // A link whose device was unplugged leads nowhere.
        const std::filesystem::path link = linkTo("input36");
        std::filesystem::remove_all(m_root / "usb3");
        EXPECT_FALSE(pluggingOf(link).has_value());
    }

} // namespace
} // namespace quadrille::rc
