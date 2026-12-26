#pragma once

#include "sim/models/sticks.hpp"
#include "sim/types/sticks_state.hpp"

#include <QtCore/QObject>
#include <QtCore/QString>
#include <QtCore/QTimer>
#include <gz/gui/Plugin.hh>
#include <gz/transport/Node.hh>
#include <tinyxml2.h>

#include <chrono>
#include <optional>

namespace quadrille::sim
{

/**
 * @brief The panel of the window of Gazebo that shows the sticks of the pilot as those of a radio,
 *        or why they are not known
 *
 * Its element in the SDF has the topic of the sticks, <topic>. What it shows is drawn by
 * SticksPanel.qml, from the properties below.
 */
class SticksPanel final : public gz::gui::Plugin
{
    Q_OBJECT
    Q_PROPERTY(QString banner READ banner NOTIFY changed)
    Q_PROPERTY(QString rollText READ rollText NOTIFY changed)
    Q_PROPERTY(QString pitchText READ pitchText NOTIFY changed)
    Q_PROPERTY(QString yawText READ yawText NOTIFY changed)
    Q_PROPERTY(QString throttleText READ throttleText NOTIFY changed)
    Q_PROPERTY(qreal roll READ roll NOTIFY changed)
    Q_PROPERTY(qreal pitch READ pitch NOTIFY changed)
    Q_PROPERTY(qreal yaw READ yaw NOTIFY changed)
    Q_PROPERTY(qreal throttle READ throttle NOTIFY changed)
    Q_PROPERTY(bool isLive READ isLive NOTIFY changed)
    Q_PROPERTY(bool isLost READ isLost NOTIFY changed)

  public:
    /** @brief The real time without a message after which no drone is there any more: twenty
     *         messages missed */
    static constexpr std::chrono::milliseconds SILENCE{1000};

    /** @brief Constructor; no drone is there */
    SticksPanel();

    /**
     * @brief Listen to the topic of the sticks; when there is none, or when it is refused, the
     *        reason is logged and the panel shows no drone
     * @param element The element of the plugin in the SDF
     */
    void LoadConfig(const tinyxml2::XMLElement *element) override;

    /** @return Why there are no sticks, or what to do; empty when they are known */
    [[nodiscard]] QString banner() const;

    /** @return The roll, from -50 to 50, with its name; "--" when it is not known */
    [[nodiscard]] QString rollText() const;

    /** @return The pitch, as rollText() */
    [[nodiscard]] QString pitchText() const;

    /** @return The yaw, as rollText() */
    [[nodiscard]] QString yawText() const;

    /** @return The throttle, from 0 to 100, as rollText() */
    [[nodiscard]] QString throttleText() const;

    /** @return The roll, from -1 to 1, to the right */
    [[nodiscard]] qreal roll() const;

    /** @return The pitch, from -1 to 1, forward */
    [[nodiscard]] qreal pitch() const;

    /** @return The yaw, from -1 to 1, to the right */
    [[nodiscard]] qreal yaw() const;

    /** @return The throttle, from 0 to 1 */
    [[nodiscard]] qreal throttle() const;

    /** @return Whether the sticks are known */
    [[nodiscard]] bool isLive() const;

    /** @return Whether the radio is lost */
    [[nodiscard]] bool isLost() const;

  signals:
    /** @brief What the panel shows has changed */
    void changed();

  private:
    /** @brief Show sticks; in the thread of the window */
    void show(const Sticks &sticks);

    Sticks m_sticks{.state = SticksState::NO_DRONE}; ///< Those shown
    QTimer m_silence;                                ///< Started again by each message
    std::optional<gz::transport::Node> m_node;       ///< The last, so destroyed first
};

} // namespace quadrille::sim
