import QtQuick
import QtQuick.Controls
import "components"

ApplicationWindow {
    width: 640
    height: 480
    visible: true
    title: qsTr("Hello World")

    TestText {
        anchors.centerIn: parent
    }
}