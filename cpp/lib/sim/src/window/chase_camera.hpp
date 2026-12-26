#pragma once

#include "window/chase_view.hpp"

#include <QtCore/QEvent>
#include <QtCore/QObject>
#include <gz/gui/Plugin.hh>
#include <tinyxml2.h>

#include <string>

namespace quadrille::sim
{

/**
 * @brief The plugin of the window of Gazebo that keeps the camera of the 3D view behind the drone
 *
 * Its element in the SDF has the name of the model to follow, <target>. Nothing else may move the
 * camera: neither CameraTracking nor InteractiveViewControl is in the window.
 */
class ChaseCamera final : public gz::gui::Plugin
{
    Q_OBJECT

  public:
    /**
     * @brief Follow the model of <target>; when there is none, the reason is logged and the camera
     *        stays where it is
     * @param element The element of the plugin in the SDF
     */
    void LoadConfig(const tinyxml2::XMLElement *element) override;

  protected:
    /**
     * @brief Move the camera before each image of the 3D view, in the thread that draws it
     *
     * Gazebo moves the drone after an image: before the next one, both are of the same time.
     */
    bool eventFilter(QObject *object, QEvent *event) override;

  private:
    /** @brief Move the camera, once the scene has it and the drone */
    void follow();

    std::string m_target; ///< Set before the images come
    ChaseView m_view;     ///< Used by the thread that draws, only
};

} // namespace quadrille::sim
