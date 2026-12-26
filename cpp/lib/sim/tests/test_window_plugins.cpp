#include "gazebo/sticks_message.hpp"
#include "sim/models/sticks.hpp"
#include "sim/types/sticks_state.hpp"

#include <gtest/gtest.h>

#include <QtCore/QCoreApplication>
#include <QtCore/QEventLoop>
#include <QtCore/QObject>
#include <QtCore/QString>
#include <QtCore/QVariant>
#include <gz/gui/Application.hh>
#include <gz/gui/GuiEvents.hh>
#include <gz/gui/MainWindow.hh>
#include <gz/gui/Plugin.hh>
#include <gz/math/Pose3.hh>
#include <gz/math/Vector3.hh>
#include <gz/msgs/joy.pb.h>
#include <gz/rendering/Camera.hh> // NOLINT(misc-include-cleaner): completes CameraPtr
#include <gz/rendering/RenderEngine.hh>
#include <gz/rendering/RenderTypes.hh>
#include <gz/rendering/RenderingIface.hh>
#include <gz/rendering/Scene.hh>
#include <gz/rendering/Visual.hh> // NOLINT(misc-include-cleaner): completes VisualPtr
#include <gz/transport/Node.hh>
#include <tinyxml2.h>

#include <stdlib.h> // NOLINT(*-deprecated-headers): setenv() comes from it
#include <unistd.h>

#include <array>
#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <functional>
#include <memory>
#include <string>

namespace quadrille::sim
{
namespace
{

    using namespace std::chrono_literals;

    /** @brief The longest a test waits for what must come, in real time */
    constexpr std::chrono::seconds PATIENCE{2};

    /** @brief The time without a message after which the panel has no drone, and some more */
    constexpr std::chrono::milliseconds A_SILENCE{1200};

    /** @brief A window of Gazebo with no display, in which a test loads the plugins */
    class WindowPluginsTest : public testing::Test
    {
      protected:
        static void SetUpTestSuite()
        {
            const std::string name = "quadrille-window-test-" + std::to_string(::getpid());
            // The window writes its log and its settings there.
            TheHome = std::filesystem::temp_directory_path() / name;
            std::filesystem::create_directories(TheHome);
            // setenv() races with a getenv() of another thread only: the window has not started.
            // NOLINTBEGIN(concurrency-mt-unsafe)
            const char *const home = std::getenv("HOME");
            FormerHome = home == nullptr ? "" : home;
            const char *const display = std::getenv("DISPLAY");
            FormerDisplay = display == nullptr ? "" : display;
            // Qt and Ogre look for the display even when they draw without one: with one that does
            // not answer, they would wait for ever.
            ASSERT_EQ(::unsetenv("DISPLAY"), 0);
            ASSERT_EQ(::setenv("HOME", TheHome.c_str(), 1), 0);
            ASSERT_EQ(::setenv("GZ_PARTITION", name.c_str(), 1), 0);
            ASSERT_EQ(::setenv("QT_QPA_PLATFORM", "offscreen", 1), 0);
            ASSERT_EQ(::setenv("QT_QUICK_BACKEND", "software", 1), 0);
            // NOLINTEND(concurrency-mt-unsafe)

            // The application keeps both.
            static std::string PROGRAM{"sim-tests"};
            static std::array<char *, 2> ARGUMENTS{PROGRAM.data(), nullptr};
            static int COUNT = 1;
            TheApplication = std::make_unique<gz::gui::Application>(COUNT, ARGUMENTS.data());
            TheApplication->AddPluginPath(QUADRILLE_SIM_PLUGIN_DIR);
        }

        static void TearDownTestSuite()
        {
            TheApplication.reset();
            // NOLINTBEGIN(concurrency-mt-unsafe): the window has ended
            EXPECT_EQ(::setenv("HOME", FormerHome.c_str(), 1), 0);
            if (!FormerDisplay.empty())
            {
                EXPECT_EQ(::setenv("DISPLAY", FormerDisplay.c_str(), 1), 0);
            }
            EXPECT_EQ(::unsetenv("GZ_PARTITION"), 0);
            // NOLINTEND(concurrency-mt-unsafe)
            std::filesystem::remove_all(TheHome);
        }

        /**
         * @brief Load a plugin in the window, as Gazebo does from the world
         * @param file The name of its library
         * @param element Its element in the SDF
         * @return The plugin, which the window owns; null when it is not loaded
         */
        static gz::gui::Plugin *Load(const std::string &file, const std::string &element)
        {
            tinyxml2::XMLDocument sdf;
            EXPECT_EQ(sdf.Parse(element.c_str()), tinyxml2::XML_SUCCESS);
            if (!TheApplication->LoadPlugin(file, sdf.RootElement()))
            {
                return nullptr;
            }
            const auto plugins = Window()->findChildren<gz::gui::Plugin *>();
            return plugins.isEmpty() ? nullptr : plugins.last();
        }

        /** @return The window of Gazebo, once a plugin is loaded */
        static gz::gui::MainWindow *Window()
        {
            return TheApplication->findChild<gz::gui::MainWindow *>();
        }

        /** @brief Take out of the window the plugin that Load() gave */
        static void Unload(const gz::gui::Plugin &plugin)
        {
            EXPECT_TRUE(
                TheApplication->RemovePlugin(plugin.CardItem()->objectName().toStdString()));
            QCoreApplication::processEvents();
        }

        /**
         * @brief Let the window run until a condition is true, or for a time at most
         * @return Whether it is true
         */
        static bool RunUntil(const std::function<bool()> &condition,
                             std::chrono::milliseconds limit = PATIENCE)
        {
            constexpr int TURN_MS = 10; // The condition is looked at as often as that.
            const auto end = std::chrono::steady_clock::now() + limit;
            while (!condition() && std::chrono::steady_clock::now() < end)
            {
                QCoreApplication::processEvents(QEventLoop::WaitForMoreEvents |
                                                    QEventLoop::AllEvents,
                                                TURN_MS);
            }
            return condition();
        }

      private:
        // NOLINTBEGIN(cppcoreguidelines-avoid-non-const-global-variables): one application a
        // process
        inline static std::filesystem::path TheHome;
        inline static std::string FormerHome;
        inline static std::string FormerDisplay;
        inline static std::unique_ptr<gz::gui::Application> TheApplication;
        // NOLINTEND(cppcoreguidelines-avoid-non-const-global-variables)
    };

    TEST_F(WindowPluginsTest, APanelWithNoTopicToListenToHasNoDrone)
    {
        for (const char *const topic : {"", "<topic/>", "<topic>not a topic</topic>"})
        {
            const gz::gui::Plugin *const panel =
                Load("SticksPanel",
                     std::string{R"(<plugin filename="SticksPanel">)"} + topic + "</plugin>");
            ASSERT_NE(panel, nullptr) << topic;
            EXPECT_EQ(panel->property("banner").toString().toStdString(), "NO DRONE") << topic;
            Unload(*panel);
        }
    }

    /** @brief The panel of the sticks, loaded, and what publishes its sticks */
    class SticksPanelTest : public WindowPluginsTest
    {
      protected:
        void SetUp() override
        {
            m_panel =
                Load("SticksPanel",
                     R"(<plugin filename="SticksPanel"><topic>/quad/sticks</topic></plugin>)");
            ASSERT_NE(m_panel, nullptr);
            m_topic = m_node.Advertise<gz::msgs::Joy>("/quad/sticks");
            ASSERT_TRUE(m_topic);
        }

        void TearDown() override
        {
            if (m_panel != nullptr)
            {
                Unload(*m_panel);
            }
        }

        void publish(const Sticks &sticks)
        {
            ASSERT_TRUE(m_topic.Publish(messageOf(sticks, 0ns)));
        }

        /** @return A text of the panel, by the name that its QML gives it */
        [[nodiscard]] std::string text(const char *name) const
        {
            return m_panel->property(name).toString().toStdString();
        }

        /** @return A yes or no of the panel, by the name that its QML gives it */
        [[nodiscard]] bool is(const char *name) const
        {
            return m_panel->property(name).toBool();
        }

        /** @brief Wait until the panel shows a banner, and expect it */
        void expectBanner(const std::string &banner)
        {
            RunUntil([this, &banner] { return text("banner") == banner; });
            EXPECT_EQ(text("banner"), banner);
        }

        /** @brief Expect the panel to show no stick at all */
        void expectNoStick()
        {
            EXPECT_EQ(text("rollText"), "ROL --");
            EXPECT_EQ(text("pitchText"), "PIT --");
            EXPECT_EQ(text("yawText"), "YAW --");
            EXPECT_EQ(text("throttleText"), "THR --");
            EXPECT_FALSE(is("isLive"));
        }

        gz::gui::Plugin *m_panel{nullptr}; ///< Owned by the window
        gz::transport::Node m_node;
        gz::transport::Node::Publisher m_topic;
    };

    /** @brief The sticks of a pilot */
    constexpr Sticks STICKS{.state = SticksState::RECEIVING,
                            .roll = 0.4F,
                            .pitch = 0.64F,
                            .yaw = -0.24F,
                            .throttle = 0.14F};

    TEST_F(SticksPanelTest, Loads)
    {
        // Its QML is made.
        EXPECT_NE(m_panel->PluginItem(), nullptr);
        EXPECT_EQ(text("banner"), "NO DRONE");
        expectNoStick();
    }

    TEST_F(SticksPanelTest, ShowsTheSticks)
    {
        publish(STICKS);

        expectBanner("");
        EXPECT_TRUE(is("isLive"));
        EXPECT_FALSE(is("isLost"));
        EXPECT_EQ(text("rollText"), "ROL +20");
        EXPECT_EQ(text("pitchText"), "PIT +32");
        EXPECT_EQ(text("yawText"), "YAW -12");
        EXPECT_EQ(text("throttleText"), "THR 14");
        EXPECT_FLOAT_EQ(m_panel->property("roll").toFloat(), 0.4F);
        EXPECT_FLOAT_EQ(m_panel->property("pitch").toFloat(), 0.64F);
        EXPECT_FLOAT_EQ(m_panel->property("yaw").toFloat(), -0.24F);
        EXPECT_FLOAT_EQ(m_panel->property("throttle").toFloat(), 0.14F);
    }

    TEST_F(SticksPanelTest, ShowsWhyThereIsNoStick)
    {
        struct Case
        {
            SticksState state;
            std::string banner;
        };
        const std::array<Case, 4> cases{
            {{.state = SticksState::NO_RADIO, .banner = "NO RADIO: MOVE A STICK"},
             {.state = SticksState::LOST, .banner = "RADIO LOST"},
             {.state = SticksState::PAUSED, .banner = "PAUSED"},
             {.state = SticksState::NO_DRONE, .banner = "NO DRONE"}}};
        for (const Case &each : cases)
        {
            publish(STICKS);
            expectBanner("");

            publish({.state = each.state});

            expectBanner(each.banner);
            expectNoStick();
            EXPECT_EQ(is("isLost"), each.state == SticksState::LOST) << each.banner;
        }
    }

    TEST_F(SticksPanelTest, WithNoMessageItHasNoDrone)
    {
        publish(STICKS);
        expectBanner("");

        // Gazebo has stopped, or its drone is gone from the world.
        EXPECT_TRUE(RunUntil([this] { return text("banner") == "NO DRONE"; }, A_SILENCE));
        expectNoStick();
    }

    TEST_F(SticksPanelTest, StaysLiveWhileTheMessagesCome)
    {
        publish(STICKS);
        expectBanner("");

        // Longer than the silence that the panel waits for, with messages all along.
        const auto end = std::chrono::steady_clock::now() + A_SILENCE;
        while (std::chrono::steady_clock::now() < end)
        {
            publish(STICKS);
            RunUntil([this] { return !is("isLive"); }, 50ms);
            ASSERT_TRUE(is("isLive"));
        }
    }

    /** @brief The camera of the 3D view, loaded, and a scene as Gazebo makes it, drawn by a test */
    class ChaseCameraTest : public WindowPluginsTest
    {
      protected:
        void SetUp() override
        {
            m_plugin = Load("ChaseCamera",
                            R"(<plugin filename="ChaseCamera"><target>quad</target></plugin>)");
            ASSERT_NE(m_plugin, nullptr);
        }

        void TearDown() override
        {
            if (m_plugin != nullptr)
            {
                Unload(*m_plugin);
            }
        }

        /** @brief Do what the 3D view does before it draws an image */
        static void DrawAnImage()
        {
            gz::gui::events::PreRender event;
            QCoreApplication::sendEvent(Window(), &event);
        }

        gz::gui::Plugin *m_plugin{nullptr}; ///< Owned by the window
    };

    TEST_F(ChaseCameraTest, WaitsForAScene)
    {
        EXPECT_NE(m_plugin->PluginItem(), nullptr);

        // The first images come before the scene is made.
        DrawAnImage();
        DrawAnImage();
    }

    TEST_F(ChaseCameraTest, MovesTheCameraOfTheViewOnly)
    {
        gz::rendering::RenderEngine *const engine =
            gz::rendering::engine("ogre2", {{"headless", "1"}});
        ASSERT_NE(engine, nullptr);
        const gz::rendering::ScenePtr scene = engine->CreateScene("scene");
        ASSERT_NE(scene, nullptr);
        const gz::rendering::CameraPtr onboard = scene->CreateCamera("onboard");
        const gz::rendering::CameraPtr view = scene->CreateCamera("view");
        scene->RootVisual()->AddChild(onboard);
        scene->RootVisual()->AddChild(view);
        // As MinimalScene marks its camera.
        view->SetUserData("user-camera", true);
        const gz::math::Pose3d start = view->WorldPose();
        const gz::math::Vector3d place{3.0, 4.0, 2.0};
        const gz::math::Vector3d behind{1.5, 4.0, 2.6};

        // The drone is not there yet.
        DrawAnImage();
        EXPECT_EQ(view->WorldPose(), start);

        const gz::rendering::VisualPtr drone = scene->CreateVisual("quad");
        scene->RootVisual()->AddChild(drone);
        drone->SetWorldPosition(place);
        DrawAnImage();
        EXPECT_NEAR(view->WorldPosition().Distance(behind), 0.0, 1e-3);
        EXPECT_EQ(onboard->WorldPose(), start);

        engine->DestroyScene(scene);
    }

} // namespace
} // namespace quadrille::sim
