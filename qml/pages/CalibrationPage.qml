pragma ComponentBehavior: Bound

import QtQuick
import QtQuick.Controls
import QtQuick.Layouts

Page {
    id: root

    required property var avmController

    signal openView360()

    padding: 12

    ColumnLayout {
        anchors.fill: parent
        spacing: 12

        Label {
            Layout.fillWidth: true
            text: qsTr("Manual calibration")
            font.pointSize: 18
            font.bold: true
        }

        Label {
            Layout.fillWidth: true
            text: qsTr("Capture a fisheye-corrected snapshot, then click corners on the flat ground/table plane only, not raised blocks or frame parts: left marker bottom-left, top-left, bottom-right, top-right; right marker bottom-left, top-left, bottom-right, top-right.")
            wrapMode: Text.WordWrap
        }

        RowLayout {
            Layout.fillWidth: true

            Label {
                text: qsTr("Checkerboard inner corners")
            }

            SpinBox {
                id: checkerboardColumnsSpinBox

                from: 3
                to: 30
                value: root.avmController.fisheyeCheckerboardColumns
                onValueModified: root.avmController.fisheyeCheckerboardColumns = checkerboardColumnsSpinBox.value
            }

            Label {
                text: qsTr("x")
            }

            SpinBox {
                id: checkerboardRowsSpinBox

                from: 3
                to: 30
                value: root.avmController.fisheyeCheckerboardRows
                onValueModified: root.avmController.fisheyeCheckerboardRows = checkerboardRowsSpinBox.value
            }

            Label {
                Layout.fillWidth: true
                text: root.avmController.fisheyeCalibrationSummary
                elide: Text.ElideRight
            }
        }

        SwipeView {
            id: swipeView

            Layout.fillWidth: true
            Layout.fillHeight: true
            clip: true

            Repeater {
                model: root.avmController.cameraRoles

                Item {
                    id: rolePage

                    required property int index
                    required property string modelData

                    ColumnLayout {
                        anchors.fill: parent
                        spacing: 10

                        RowLayout {
                            Layout.fillWidth: true

                            Label {
                                Layout.fillWidth: true
                                text: qsTr("%1 camera: %2/%3 points")
                                    .arg(rolePage.modelData)
                                    .arg(root.avmController.pointCount(rolePage.index))
                                    .arg(root.avmController.requiredPointCount())
                                font.bold: true
                            }

                            Button {
                                text: qsTr("Undo")
                                enabled: root.avmController.pointCount(rolePage.index) > 0
                                onClicked: root.avmController.undoPoint(rolePage.index)
                            }

                            Button {
                                text: qsTr("Start")
                                enabled: root.avmController.selectedCameraIndexForRole(rolePage.index) >= 0
                                onClicked: root.avmController.startCameraForRole(rolePage.index)
                            }

                            Button {
                                text: qsTr("Capture")
                                enabled: root.avmController.selectedCameraIndexForRole(rolePage.index) >= 0
                                onClicked: {
                                    const snapshotUrl = root.avmController.captureCalibrationSnapshot(rolePage.index)
                                    if (snapshotUrl.length > 0)
                                        snapshotImage.source = snapshotUrl
                                }
                            }

                            Button {
                                text: qsTr("Clear")
                                enabled: root.avmController.pointCount(rolePage.index) > 0
                                onClicked: root.avmController.clearPoints(rolePage.index)
                            }

                            Button {
                                text: qsTr("Reset All")
                                onClicked: root.avmController.resetCalibration()
                            }
                        }

                        RowLayout {
                            Layout.fillWidth: true

                            Label {
                                Layout.fillWidth: true
                                text: {
                                    root.avmController.fisheyeCalibrationSummary
                                    return qsTr("Lens: %1/%2 samples%3")
                                        .arg(root.avmController.fisheyeCalibrationSampleCount(rolePage.index))
                                        .arg(root.avmController.requiredFisheyeCalibrationSamples())
                                        .arg(root.avmController.fisheyeCalibrated(rolePage.index) ? qsTr(", calibrated") : "")
                                }
                            }

                            Button {
                                text: qsTr("Capture lens sample")
                                enabled: root.avmController.selectedCameraIndexForRole(rolePage.index) >= 0
                                onClicked: root.avmController.captureFisheyeCalibrationSample(rolePage.index)
                            }

                            Button {
                                text: qsTr("Calibrate lens")
                                enabled: {
                                    root.avmController.fisheyeCalibrationSummary
                                    return root.avmController.fisheyeCalibrationSampleCount(rolePage.index) >= root.avmController.requiredFisheyeCalibrationSamples()
                                }
                                onClicked: root.avmController.calibrateFisheyeForRole(rolePage.index)
                            }

                            Button {
                                text: qsTr("Clear samples")
                                enabled: {
                                    root.avmController.fisheyeCalibrationSummary
                                    return root.avmController.fisheyeCalibrationSampleCount(rolePage.index) > 0
                                }
                                onClicked: root.avmController.clearFisheyeCalibrationSamples(rolePage.index)
                            }

                            Button {
                                text: qsTr("Reset lens")
                                enabled: {
                                    root.avmController.fisheyeCalibrationSummary
                                    return root.avmController.fisheyeCalibrated(rolePage.index)
                                }
                                onClicked: root.avmController.resetFisheyeCalibration(rolePage.index)
                            }
                        }

                        Rectangle {
                            id: pointSurface

                            Layout.fillWidth: true
                            Layout.fillHeight: true
                            Layout.minimumHeight: 260
                            color: "#111827"
                            border.color: root.avmController.roleCalibrated(rolePage.index) ? "#40b143" : "#475569"
                            radius: 8

                            readonly property real imageScale: snapshotImage.status === Image.Ready
                                ? Math.min(width / snapshotImage.sourceSize.width, height / snapshotImage.sourceSize.height)
                                : 1
                            readonly property real paintedWidth: snapshotImage.status === Image.Ready
                                ? snapshotImage.sourceSize.width * imageScale
                                : width
                            readonly property real paintedHeight: snapshotImage.status === Image.Ready
                                ? snapshotImage.sourceSize.height * imageScale
                                : height
                            readonly property real paintedX: (width - paintedWidth) / 2
                            readonly property real paintedY: (height - paintedHeight) / 2

                            Image {
                                id: snapshotImage

                                anchors.fill: parent
                                anchors.margins: 1
                                fillMode: Image.PreserveAspectFit
                                cache: false
                                asynchronous: true
                                source: root.avmController.snapshotUrlForRole(rolePage.index)
                            }

                            Label {
                                anchors.centerIn: parent
                                visible: snapshotImage.status !== Image.Ready
                                width: parent.width - 32
                                text: root.avmController.selectedCameraIndexForRole(rolePage.index) >= 0
                                    ? qsTr("Start the camera, wait for frames, then capture a fisheye-corrected snapshot")
                                    : qsTr("Assign a camera to %1 on the Cameras page first").arg(rolePage.modelData)
                                horizontalAlignment: Text.AlignHCenter
                                wrapMode: Text.WordWrap
                                color: "#CBD5E1"
                            }

                            Repeater {
                                model: {
                                    root.avmController.calibrationRevision
                                    return root.avmController.pointsForRole(rolePage.index)
                                }

                                Rectangle {
                                    id: pointMarker

                                    required property int index
                                    required property point modelData

                                    width: 24
                                    height: 24
                                    radius: 12
                                    x: pointSurface.paintedX + pointMarker.modelData.x * pointSurface.paintedWidth - width / 2
                                    y: pointSurface.paintedY + pointMarker.modelData.y * pointSurface.paintedHeight - height / 2
                                    color: "#ea7125"
                                    border.color: "white"

                                    Label {
                                        anchors.centerIn: parent
                                        text: pointMarker.index + 1
                                        color: "white"
                                        font.bold: true
                                    }
                                }
                            }

                            MouseArea {
                                anchors.fill: parent
                                enabled: snapshotImage.status === Image.Ready
                                    && root.avmController.pointCount(rolePage.index) < root.avmController.requiredPointCount()
                                onClicked: {
                                    const normalizedX = (mouseX - pointSurface.paintedX) / pointSurface.paintedWidth
                                    const normalizedY = (mouseY - pointSurface.paintedY) / pointSurface.paintedHeight
                                    if (normalizedX >= 0 && normalizedX <= 1 && normalizedY >= 0 && normalizedY <= 1)
                                        root.avmController.addPoint(rolePage.index, normalizedX, normalizedY)
                                }
                            }
                        }

                        RowLayout {
                            Layout.fillWidth: true

                            Button {
                                text: qsTr("Save calibration")
                                onClicked: root.avmController.saveCalibration()
                            }

                            Button {
                                text: qsTr("Next camera")
                                enabled: swipeView.currentIndex < swipeView.count - 1
                                onClicked: swipeView.currentIndex += 1
                            }

                            Item {
                                Layout.fillWidth: true
                            }

                            Button {
                                text: qsTr("Open 360 View")
                                enabled: root.avmController.calibrationComplete
                                onClicked: root.openView360()
                            }
                        }
                    }
                }
            }
        }

        Label {
            Layout.fillWidth: true
            text: root.avmController.calibrationSummary
            color: root.avmController.calibrationComplete ? "#86efac" : "#FDE68A"
            wrapMode: Text.WordWrap
        }

        Label {
            Layout.fillWidth: true
            text: root.avmController.snapshotStatus
            color: "#CBD5E1"
            wrapMode: Text.WordWrap
        }

        Label {
            Layout.fillWidth: true
            text: qsTr("Calibration file: %1").arg(root.avmController.calibrationFilePath)
            color: "#CBD5E1"
            wrapMode: Text.WordWrap
        }

        Label {
            Layout.fillWidth: true
            text: qsTr("Lens calibration file: %1").arg(root.avmController.fisheyeCalibrationFilePath)
            color: "#CBD5E1"
            wrapMode: Text.WordWrap
        }
    }
}
