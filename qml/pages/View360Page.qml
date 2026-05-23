pragma ComponentBehavior: Bound

import QtQuick
import QtQuick.Controls
import QtQuick.Layouts

Page {
    id: root

    required property var avmController

    signal openCalibration()

    padding: 12

    ColumnLayout {
        anchors.fill: parent
        spacing: 12

        RowLayout {
            Layout.fillWidth: true

            Label {
                Layout.fillWidth: true
                text: qsTr("360 View")
                font.pointSize: 18
                font.bold: true
            }

            Button {
                text: qsTr("Recalibrate")
                onClicked: root.openCalibration()
            }

            CheckBox {
                text: qsTr("Debug")
                checked: root.avmController.debugOutputEnabled
                onToggled: root.avmController.debugOutputEnabled = checked
            }

            Button {
                text: qsTr("Build Preview")
                enabled: root.avmController.calibrationComplete
                onClicked: {
                    const stitchedUrl = root.avmController.buildStitchedSnapshotView()
                    if (stitchedUrl.length > 0)
                        stitchedImage.source = stitchedUrl
                }
            }
        }

        Rectangle {
            Layout.fillWidth: true
            Layout.fillHeight: true
            color: "#020617"
            border.color: root.avmController.calibrationComplete ? "#40b143" : "#ea7125"
            radius: 8

            Image {
                id: stitchedImage

                anchors.fill: parent
                anchors.margins: 1
                fillMode: Image.PreserveAspectFit
                cache: false
                asynchronous: true
                source: root.avmController.stitchedImageUrl
            }

            Label {
                anchors.centerIn: parent
                visible: stitchedImage.status !== Image.Ready
                width: parent.width - 48
                text: root.avmController.calibrationComplete
                    ? qsTr("Capture snapshots for all 4 cameras, then build a stitched preview.")
                    : qsTr("Calibration is incomplete. Calibrate all 4 cameras before starting the stitched view.")
                horizontalAlignment: Text.AlignHCenter
                wrapMode: Text.WordWrap
                color: "#CBD5E1"
            }
        }

        Label {
            Layout.fillWidth: true
            text: root.avmController.stitchStatus
            color: "#CBD5E1"
            wrapMode: Text.WordWrap
        }

        Label {
            Layout.fillWidth: true
            visible: root.avmController.debugOutputEnabled
            text: qsTr("Debug folder: %1").arg(root.avmController.debugInfoFolder)
            color: "#CBD5E1"
            wrapMode: Text.WordWrap
        }

        RowLayout {
            Layout.fillWidth: true

            Label {
                Layout.fillWidth: true
                text: root.avmController.calibrationSummary
                color: root.avmController.calibrationComplete ? "#86efac" : "#FDE68A"
                wrapMode: Text.WordWrap
            }

            Button {
                text: qsTr("Open Calibration")
                visible: !root.avmController.calibrationComplete
                onClicked: root.openCalibration()
            }
        }
    }
}
