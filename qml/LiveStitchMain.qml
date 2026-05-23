import QtQuick
import QtQuick.Controls
import QtQuick.Layouts
import View360.Live

ApplicationWindow {
    id: root

    width: 1100
    height: 900
    visible: true
    title: qsTr("View360 Live")
    color: "#0b1220"

    ColumnLayout {
        anchors.fill: parent
        spacing: 0

        ToolBar {
            Layout.fillWidth: true

            RowLayout {
                anchors.fill: parent
                anchors.leftMargin: 12
                anchors.rightMargin: 12
                spacing: 12

                Button {
                    text: LiveStitch.running ? qsTr("Stop") : qsTr("Start")
                    onClicked: LiveStitch.running ? LiveStitch.stop() : LiveStitch.start()
                }

                Label {
                    text: qsTr("%1 fps").arg(LiveStitch.fps.toFixed(1))
                    color: "#E5E7EB"
                }

                Label {
                    Layout.fillWidth: true
                    text: LiveStitch.status
                    color: "#CBD5E1"
                    elide: Text.ElideRight
                }

                Label {
                    visible: LiveStitch.profileSummary.length > 0
                    text: LiveStitch.profileSummary
                    color: "#FDE68A"
                    font.pixelSize: 12
                    elide: Text.ElideRight
                    Layout.maximumWidth: root.width * 0.55
                }
            }
        }

        LiveStitchFrame {
            Layout.fillWidth: true
            Layout.fillHeight: true
            controller: LiveStitch
        }
    }
}