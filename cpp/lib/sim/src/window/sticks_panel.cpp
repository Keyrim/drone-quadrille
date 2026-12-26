#include "window/sticks_panel.hpp"

#include "gazebo/sticks_message.hpp"
#include "sim/models/sticks.hpp"
#include "sim/types/sticks_state.hpp"
#include "window/stick_texts.hpp"

#include <QtCore/QMetaObject>
#include <QtCore/QObject>
#include <QtCore/QString>
#include <QtCore/QTimer>
#include <QtCore/qnamespace.h>
#include <QtCore/qtmetamacros.h>
#include <QtCore/qtypes.h>
#include <gz/common/Console.hh>
#include <gz/gui/Plugin.hh>
#include <gz/msgs/joy.pb.h>
#include <gz/plugin/Register.hh>
#include <tinyxml2.h>

#include <exception>
#include <functional>
#include <string>
#include <string_view>

namespace quadrille::sim
{

namespace
{

    /** @brief What is shown in the place of a number that is not known */
    constexpr std::string_view UNKNOWN = "--";

    /** @brief The text of a stick: its name, then its number when it is known */
    QString textOf(std::string_view name, bool isKnown, const std::string &number)
    {
        std::string text{name};
        text += ' ';
        text += isKnown ? std::string_view{number} : UNKNOWN;
        return QString::fromStdString(text);
    }

} // namespace

SticksPanel::SticksPanel()
{
    m_silence.setSingleShot(true);
    m_silence.setInterval(SILENCE);
    QObject::connect(&m_silence, &QTimer::timeout, this, [this] {
        show({.state = SticksState::NO_DRONE});
    });
}

void SticksPanel::LoadConfig(const tinyxml2::XMLElement *element)
{
    if (title.empty())
    {
        title = "Sticks";
    }
    const tinyxml2::XMLElement *const topic =
        element == nullptr ? nullptr : element->FirstChildElement("topic");
    const char *const name = topic == nullptr ? nullptr : topic->GetText();
    if (name == nullptr)
    {
        gzerr << "The panel of the sticks has no <topic>: it shows none" << '\n';
        return;
    }
    const std::function<void(const gz::msgs::Joy &)> take = [this](const gz::msgs::Joy &message) {
        // In a thread of gz-transport: shown in the one of the window. When the panel is destroyed
        // meanwhile, Qt drops the call.
        QMetaObject::invokeMethod(
            this,
            [this, sticks = sticksOf(message)] {
                show(sticks);
                m_silence.start();
            },
            Qt::QueuedConnection);
    };
    // gz-transport may throw, from the making of the node on (CPP-5).
    try
    {
        m_node.emplace();
        if (!m_node->Subscribe(name, take))
        {
            gzerr << "The panel of the sticks shows none: the topic [" << name << "] is refused"
                  << '\n';
        }
    }
    catch (const std::exception &error)
    {
        gzerr << "The panel of the sticks shows none: [" << name << "]: " << error.what() << '\n';
    }
}

QString SticksPanel::banner() const
{
    return QString::fromStdString(std::string{bannerOf(m_sticks.state)});
}

QString SticksPanel::rollText() const
{
    return textOf("ROL", isLive(), signedTextOf(centredNumberOf(m_sticks.roll)));
}

QString SticksPanel::pitchText() const
{
    return textOf("PIT", isLive(), signedTextOf(centredNumberOf(m_sticks.pitch)));
}

QString SticksPanel::yawText() const
{
    return textOf("YAW", isLive(), signedTextOf(centredNumberOf(m_sticks.yaw)));
}

QString SticksPanel::throttleText() const
{
    return textOf("THR", isLive(), std::to_string(throttleNumberOf(m_sticks.throttle)));
}

qreal SticksPanel::roll() const
{
    return m_sticks.roll;
}

qreal SticksPanel::pitch() const
{
    return m_sticks.pitch;
}

qreal SticksPanel::yaw() const
{
    return m_sticks.yaw;
}

qreal SticksPanel::throttle() const
{
    return m_sticks.throttle;
}

bool SticksPanel::isLive() const
{
    return m_sticks.state == SticksState::RECEIVING;
}

bool SticksPanel::isLost() const
{
    return m_sticks.state == SticksState::LOST;
}

void SticksPanel::show(const Sticks &sticks)
{
    m_sticks = sticks;
    emit changed();
}

} // namespace quadrille::sim

GZ_ADD_PLUGIN(quadrille::sim::SticksPanel, gz::gui::Plugin)
