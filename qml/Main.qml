import QtQuick
import QtQuick.Controls

ApplicationWindow {
    width: 640
    height: 480
    visible: true
    title: qsTr("View360")

    Loader {
        anchors.fill: parent
        source: "pages/CameraPage.qml"
    }
}