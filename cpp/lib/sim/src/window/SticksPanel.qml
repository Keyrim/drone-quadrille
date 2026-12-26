// The sticks of the pilot, as those of a radio: yaw and throttle on the left, roll and pitch on the
// right. What it shows comes from the plugin, _SticksPanel (sticks_panel.hpp).
import QtQuick

Rectangle {
    id: panel

    implicitWidth: 300
    implicitHeight: 170
    color: "#80000000"

    // White with sticks, red once the radio is lost, grey for the rest.
    readonly property color lines: _SticksPanel.isLive ? "white"
                                   : _SticksPanel.isLost ? "#ff3030" : "#909090"

    // A stick, in the square of its travel, with the two texts under it.
    component Stick: Item {
        id: stick

        property real across: 0 // From -1 to 1, to the right.
        property real up: 0 // From -1 to 1.
        property string upText
        property string acrossText

        width: 110
        height: 150

        Rectangle {
            id: square

            width: 110
            height: 110
            color: "transparent"
            border.color: panel.lines
            border.width: 1

            Rectangle {
                anchors.centerIn: parent
                width: parent.width
                height: 1
                color: panel.lines
                opacity: 0.4
            }
            Rectangle {
                anchors.centerIn: parent
                width: 1
                height: parent.height
                color: panel.lines
                opacity: 0.4
            }
            Rectangle {
                id: dot

                readonly property real travel: (square.width - width) / 2

                x: travel * (1 + stick.across)
                y: travel * (1 - stick.up)
                width: 12
                height: 12
                radius: 6
                color: "white"
                visible: _SticksPanel.isLive
            }
        }
        // At a fixed place, not centred: a number that gets longer does not move its name.
        Column {
            x: 26
            anchors.top: square.bottom
            anchors.topMargin: 3

            Text {
                text: stick.upText
                color: "white"
                font.family: "monospace"
                font.pixelSize: 14
            }
            Text {
                text: stick.acrossText
                color: "white"
                font.family: "monospace"
                font.pixelSize: 14
            }
        }
    }

    Stick {
        x: 25
        y: 10
        across: _SticksPanel.yaw
        up: 2 * _SticksPanel.throttle - 1
        upText: _SticksPanel.throttleText
        acrossText: _SticksPanel.yawText
    }

    Stick {
        x: 165
        y: 10
        across: _SticksPanel.roll
        up: _SticksPanel.pitch
        upText: _SticksPanel.pitchText
        acrossText: _SticksPanel.rollText
    }

    Rectangle {
        x: 0
        y: 47
        width: parent.width
        height: 36
        color: "#c0000000"
        visible: banner.text !== ""

        Text {
            id: banner

            anchors.fill: parent
            anchors.margins: 4
            horizontalAlignment: Text.AlignHCenter
            verticalAlignment: Text.AlignVCenter
            text: _SticksPanel.banner
            color: _SticksPanel.isLost ? panel.lines : "white"
            font.bold: true
            font.pixelSize: 24
            fontSizeMode: Text.Fit
            minimumPixelSize: 12
        }
    }
}
