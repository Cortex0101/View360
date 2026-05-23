import QtQuick
import QtQuick.Controls
import QtQuick.Layouts

ApplicationWindow {
    id: root
    property var avmController

    width: 640
    height: 480
    visible: true
    title: qsTr("View360")

    ColumnLayout {
        anchors.fill: parent
        spacing: 0

        TabBar {
            id: navigationBar

            Layout.fillWidth: true
            onCurrentIndexChanged: root.loadPage()

            TabButton { text: qsTr("Cameras") }
            TabButton { text: qsTr("Calibration") }
            TabButton { text: qsTr("360 View") }
        }

        Loader {
            id: pageLoader

            Layout.fillWidth: true
            Layout.fillHeight: true
            asynchronous: true
        }

        Connections {
            target: pageLoader.item
            ignoreUnknownSignals: true

            function onOpenCalibration() {
                navigationBar.currentIndex = 1
            }

            function onOpenView360() {
                navigationBar.currentIndex = 2
            }
        }
    }

    function loadPage() {
        const pageSource = navigationBar.currentIndex === 0 ? "pages/CameraPage.qml"
            : navigationBar.currentIndex === 1 ? "pages/CalibrationPage.qml"
            : "pages/View360Page.qml"
        const pageProperties = { "avmController": root.avmController }
        pageLoader.setSource(pageSource, pageProperties)
    }

    Component.onCompleted: loadPage()
}