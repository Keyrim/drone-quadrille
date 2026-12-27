#include "window/chase_camera.hpp"

#include <QtCore/QEvent>
#include <QtCore/QObject>
#include <gz/common/Console.hh>
#include <gz/gui/Application.hh>
#include <gz/gui/GuiEvents.hh>
#include <gz/gui/MainWindow.hh>
#include <gz/gui/Plugin.hh>
#include <gz/math/Pose3.hh>
#include <gz/plugin/Register.hh>
#include <gz/rendering/Camera.hh>
#include <gz/rendering/Node.hh>
#include <gz/rendering/RenderTypes.hh>
#include <gz/rendering/RenderingIface.hh>
#include <gz/rendering/Scene.hh>
#include <tinyxml2.h>

#include <chrono>
#include <memory>
#include <optional>
#include <string>
#include <variant>

namespace quadrille::sim
{

namespace
{

    /** @brief The name of what MinimalScene sets to true on the camera of the 3D view */
    const std::string USER_CAMERA = "user-camera";

    /** @return The camera of the 3D view; null when the scene has none yet */
    gz::rendering::CameraPtr cameraOf(const gz::rendering::Scene &scene)
    {
        for (unsigned int i = 0; i < scene.SensorCount(); ++i)
        {
            auto camera = std::dynamic_pointer_cast<gz::rendering::Camera>(scene.SensorByIndex(i));
            if (camera == nullptr || !camera->HasUserData(USER_CAMERA))
            {
                continue;
            }
            const gz::rendering::Variant isUserCamera = camera->UserData(USER_CAMERA);
            const bool *const is = std::get_if<bool>(&isUserCamera);
            if (is != nullptr && *is)
            {
                return camera;
            }
        }
        return nullptr;
    }

} // namespace

void ChaseCamera::LoadConfig(const tinyxml2::XMLElement *element)
{
    if (title.empty())
    {
        title = "Chase camera";
    }
    const tinyxml2::XMLElement *const target =
        element == nullptr ? nullptr : element->FirstChildElement("target");
    const char *const name = target == nullptr ? nullptr : target->GetText();
    if (name == nullptr)
    {
        gzerr << "The chase camera has no <target>: it follows nothing" << '\n';
        return;
    }
    m_target = name;
    gz::gui::App()->findChild<gz::gui::MainWindow *>()->installEventFilter(this);
}

bool ChaseCamera::eventFilter(QObject *object, QEvent *event)
{
    if (event->type() == gz::gui::events::PreRender::kType)
    {
        follow();
    }
    return QObject::eventFilter(object, event);
}

void ChaseCamera::follow()
{
    // Looked for at each image: none is there at first, and a reset may make the drone again.
    const gz::rendering::ScenePtr scene = gz::rendering::sceneFromFirstRenderEngine();
    if (scene == nullptr || !scene->IsInitialized())
    {
        return;
    }
    const gz::rendering::NodePtr drone = scene->NodeByName(m_target);
    const gz::rendering::CameraPtr camera = cameraOf(*scene);
    if (drone == nullptr || camera == nullptr)
    {
        return;
    }
    const std::optional<gz::math::Pose3d> pose =
        m_view.update(drone->WorldPose(), std::chrono::steady_clock::now());
    if (pose)
    {
        camera->SetWorldPose(*pose);
    }
}

} // namespace quadrille::sim

GZ_ADD_PLUGIN(quadrille::sim::ChaseCamera, gz::gui::Plugin)
