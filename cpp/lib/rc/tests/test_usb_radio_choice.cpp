#include "rc/linux/usb_radio_choice.hpp"

#include "rc/linux/abs_usb_radio_port.hpp"

#include <gtest/gtest.h>

#include <map>
#include <vector>

namespace quadrille::rc
{
namespace
{

    using Attempt = UsbRadioChoice::Attempt;
    using OpenResult = AbsUsbRadioPort::OpenResult;

    // Three devices, whose numbers are not in the order of their plugging.
    constexpr UsbInputDevice FIRST{.event = 17, .plugging = 9};
    constexpr UsbInputDevice SECOND{.event = 9, .plugging = 20};
    constexpr UsbInputDevice THIRD{.event = 4, .plugging = 35};
    constexpr UsbInputDevice FOURTH{.event = 5, .plugging = 36};

    // NOLINTNEXTLINE(readability-identifier-naming): a GoogleTest fixture is abstract until TEST_F
    class UsbRadioChoiceTest : public ::testing::Test
    {
      protected:
        /** @brief Look among all the devices plugged in */
        OpenResult chooseAny(const std::vector<UsbInputDevice> &devices)
        {
            return m_choice.chooseAny(devices, m_tryToHold);
        }

        /** @brief Look among those plugged in after the one held */
        OpenResult chooseNewer(const std::vector<UsbInputDevice> &devices)
        {
            return m_choice.chooseNewer(devices, m_tryToHold);
        }

        /** @brief Look for a newer one several times, and check that each look finds none */
        void expectNoneNewer(const std::vector<UsbInputDevice> &devices)
        {
            constexpr int LOOKS{5};
            for (int look = 0; look < LOOKS; ++look)
            {
                EXPECT_EQ(chooseNewer(devices), OpenResult::NONE) << look;
            }
        }

        /** @brief Hold the second device, with no other one there, and forget that it was tried */
        void holdTheSecond()
        {
            m_attempts[SECOND.event] = Attempt::OK;
            ASSERT_EQ(chooseAny({SECOND}), OpenResult::OK);
            m_tried.clear();
        }

        std::map<unsigned, Attempt> m_attempts; ///< What comes of each device, by its number
        std::vector<unsigned> m_tried;          ///< The numbers of those tried, in order

      private:
        UsbRadioChoice m_choice;
        UsbRadioChoice::TryToHold m_tryToHold{[this](const UsbInputDevice &device) {
            m_tried.push_back(device.event);
            return m_attempts.at(device.event);
        }};
    };

    TEST_F(UsbRadioChoiceTest, TheLastPluggedInIsTriedFirst)
    {
        for (const UsbInputDevice &device : {FIRST, SECOND, THIRD})
        {
            m_attempts[device.event] = Attempt::REFUSED;
        }

        EXPECT_EQ(chooseAny({FIRST, THIRD, SECOND}), OpenResult::NONE);

        EXPECT_EQ(m_tried, (std::vector<unsigned>{4, 9, 17}));
    }

    TEST_F(UsbRadioChoiceTest, TheFirstFreeOneIsHeld)
    {
        m_attempts = {{FIRST.event, Attempt::OK},
                      {SECOND.event, Attempt::OK},
                      {THIRD.event, Attempt::TAKEN}};

        EXPECT_EQ(chooseAny({FIRST, SECOND, THIRD}), OpenResult::OK);

        EXPECT_EQ(m_tried, (std::vector<unsigned>{4, 9}));
    }

    TEST_F(UsbRadioChoiceTest, TakenIsToldWhenNoneIsFree)
    {
        m_attempts = {{FIRST.event, Attempt::CLOSED},
                      {SECOND.event, Attempt::TAKEN},
                      {THIRD.event, Attempt::REFUSED}};

        EXPECT_EQ(chooseAny({FIRST, SECOND, THIRD}), OpenResult::TAKEN);
        EXPECT_EQ(chooseAny({FIRST, THIRD}), OpenResult::NONE);
        EXPECT_EQ(chooseAny({}), OpenResult::NONE);
    }

    TEST_F(UsbRadioChoiceTest, OnlyWhatWasPluggedInAfterIsNewer)
    {
        holdTheSecond();
        m_attempts[FIRST.event] = Attempt::OK;
        m_attempts[THIRD.event] = Attempt::OK;

        EXPECT_EQ(chooseNewer({FIRST, SECOND, THIRD}), OpenResult::OK);
        EXPECT_EQ(m_tried, (std::vector<unsigned>{4}));

        // It is now the one held: nothing is newer.
        EXPECT_EQ(chooseNewer({FIRST, SECOND, THIRD}), OpenResult::NONE);
        EXPECT_EQ(m_tried, (std::vector<unsigned>{4}));
    }

    TEST_F(UsbRadioChoiceTest, ADeviceRefusedIsTriedOnce)
    {
        holdTheSecond();
        m_attempts[THIRD.event] = Attempt::REFUSED;
        m_attempts[FOURTH.event] = Attempt::TAKEN;

        expectNoneNewer({SECOND, THIRD});
        EXPECT_EQ(m_tried, (std::vector<unsigned>{4}));

        // Taken by another program: told at the look that tries it only.
        EXPECT_EQ(chooseNewer({SECOND, THIRD, FOURTH}), OpenResult::TAKEN);
        expectNoneNewer({SECOND, THIRD, FOURTH});
        EXPECT_EQ(m_tried, (std::vector<unsigned>{4, 5}));
    }

    TEST_F(UsbRadioChoiceTest, ADeviceStillClosedIsTriedAgain)
    {
        holdTheSecond();
        m_attempts[THIRD.event] = Attempt::CLOSED;
        EXPECT_EQ(chooseNewer({SECOND, THIRD}), OpenResult::NONE);
        EXPECT_EQ(chooseNewer({SECOND, THIRD}), OpenResult::NONE);

        m_attempts[THIRD.event] = Attempt::OK;

        EXPECT_EQ(chooseNewer({SECOND, THIRD}), OpenResult::OK);
        EXPECT_EQ(m_tried, (std::vector<unsigned>{4, 4, 4}));
    }

    TEST_F(UsbRadioChoiceTest, ADevicePluggedInAgainIsTriedAgain)
    {
        holdTheSecond();
        m_attempts[THIRD.event] = Attempt::REFUSED;
        EXPECT_EQ(chooseNewer({SECOND, THIRD}), OpenResult::NONE);

        // Linux gives the number of the one unplugged to the one plugged in after.
        m_attempts[THIRD.event] = Attempt::OK;
        const UsbInputDevice again{.event = THIRD.event, .plugging = THIRD.plugging + 1};

        EXPECT_EQ(chooseNewer({SECOND, again}), OpenResult::OK);
        EXPECT_EQ(m_tried, (std::vector<unsigned>{4, 4}));
    }

    TEST_F(UsbRadioChoiceTest, WithNoneHeldEachIsTriedAgain)
    {
        holdTheSecond();
        m_attempts[THIRD.event] = Attempt::TAKEN;
        EXPECT_EQ(chooseNewer({SECOND, THIRD}), OpenResult::TAKEN);

        // The one held is unplugged, and the other program ends.
        m_attempts[THIRD.event] = Attempt::OK;

        EXPECT_EQ(chooseAny({THIRD}), OpenResult::OK);
        EXPECT_EQ(m_tried, (std::vector<unsigned>{4, 4}));
    }

    TEST_F(UsbRadioChoiceTest, WhatWasRefusedWithNoneHeldIsNotTriedAgain)
    {
        m_attempts = {{SECOND.event, Attempt::OK},
                      {THIRD.event, Attempt::REFUSED},
                      {FOURTH.event, Attempt::TAKEN}};
        ASSERT_EQ(chooseAny({SECOND, THIRD, FOURTH}), OpenResult::OK);
        ASSERT_EQ(m_tried, (std::vector<unsigned>{5, 4, 9}));

        expectNoneNewer({SECOND, THIRD, FOURTH});

        EXPECT_EQ(m_tried, (std::vector<unsigned>{5, 4, 9}));
    }

    TEST_F(UsbRadioChoiceTest, WhatWasSetAsideForARadioIsTriedAgainForTheNextOne)
    {
        holdTheSecond();
        m_attempts[THIRD.event] = Attempt::REFUSED;
        expectNoneNewer({SECOND, THIRD});
        ASSERT_EQ(m_tried, (std::vector<unsigned>{4}));

        // The second one is freed and held again, while the third one may not be opened.
        m_attempts[THIRD.event] = Attempt::CLOSED;
        ASSERT_EQ(chooseAny({SECOND, THIRD}), OpenResult::OK);
        m_attempts[THIRD.event] = Attempt::OK;

        EXPECT_EQ(chooseNewer({SECOND, THIRD}), OpenResult::OK);
    }

} // namespace
} // namespace quadrille::rc
