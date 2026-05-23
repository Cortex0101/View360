pragma ComponentBehavior: Bound

import QtQuick
import QtQuick.Controls
import QtQuick.Layouts
import QtMultimedia

Page {
	id: root
	required property var avmController

	padding: 12

	MediaDevices {
		id: mediaDevices
	}

	readonly property int preferredPixelCount: 640 * 480

	function selectorIndexForRole(roleIndex) {
		return root.avmController.selectedCameraIndexForRole(roleIndex) + 1
	}

	function preferredCameraFormat(cameraDevice) {
		if (!cameraDevice || !cameraDevice.videoFormats || cameraDevice.videoFormats.length === 0)
			return null

		let smallestFormat = cameraDevice.videoFormats[0]
		let preferredFormat = null
		let preferredArea = 0

		for (let formatIndex = 0; formatIndex < cameraDevice.videoFormats.length; ++formatIndex) {
			const format = cameraDevice.videoFormats[formatIndex]
			const area = format.resolution.width * format.resolution.height

			if (area < smallestFormat.resolution.width * smallestFormat.resolution.height)
				smallestFormat = format

			if (area <= root.preferredPixelCount && area >= preferredArea) {
				preferredFormat = format
				preferredArea = area
			}
		}

		const selectedFormat = preferredFormat !== null ? preferredFormat : smallestFormat
		return selectedFormat
	}

	ColumnLayout {
		anchors.fill: parent
		spacing: 12

		Label {
			Layout.fillWidth: true
			text: qsTr("Assign each live preview to a logical role. These assignments are shared with calibration and 360 view.")
			wrapMode: Text.WordWrap
		}

		Label {
			Layout.fillWidth: true
			text: root.avmController.deviceAssignmentSummary
			color: "#CBD5E1"
			wrapMode: Text.WordWrap
		}

		GridLayout {
			Layout.fillWidth: true
			Layout.fillHeight: true
			columns: 2
			rowSpacing: 12
			columnSpacing: 12

			Repeater {
				model: 4

				Rectangle {
					id: cameraTile

					required property int index
					readonly property int selectedDeviceIndex: cameraSelector.currentIndex - 1
					readonly property var selectedCameraDevice: selectedDeviceIndex >= 0
						&& selectedDeviceIndex < mediaDevices.videoInputs.length
						? mediaDevices.videoInputs[selectedDeviceIndex]
						: null
					readonly property var selectedCameraFormat: root.preferredCameraFormat(selectedCameraDevice)

					Layout.fillWidth: true
					Layout.fillHeight: true
					Layout.minimumWidth: 220
					Layout.minimumHeight: 160
					color: "#111827"
					border.color: camera.active ? "#22c55e" : "#334155"
					radius: 6

					CaptureSession {
						camera: Camera {
							id: camera

							cameraDevice: cameraTile.selectedCameraDevice
							cameraFormat: cameraTile.selectedCameraFormat
							active: cameraTile.selectedCameraDevice !== null
						}
						videoOutput: videoOutput
					}

					VideoOutput {
						id: videoOutput

						anchors.fill: parent
						anchors.margins: 1
						fillMode: VideoOutput.PreserveAspectCrop
					}

					Rectangle {
						anchors.left: parent.left
						anchors.right: parent.right
						anchors.bottom: parent.bottom
						height: controlsLayout.implicitHeight + 16
						color: "#CC020617"

						RowLayout {
							id: controlsLayout

							anchors.fill: parent
							anchors.margins: 8
							spacing: 8

							Label {
								Layout.alignment: Qt.AlignVCenter
								text: root.avmController.roleName(cameraTile.index)
								color: "white"
								font.bold: true
							}

							ComboBox {
								id: cameraSelector

								Layout.fillWidth: true
								model: [qsTr("No camera")].concat(root.avmController.availableCameraDescriptions)
								enabled: count > 1
								displayText: currentText

								Component.onCompleted: currentIndex = root.selectorIndexForRole(cameraTile.index)

								onActivated: root.avmController.setSelectedCameraIndexForRole(cameraTile.index, currentIndex - 1)
							}
						}
					}

					Label {
						anchors.centerIn: parent
						visible: cameraTile.selectedCameraDevice === null
						text: mediaDevices.videoInputs.length > 0
							? qsTr("Assign a camera to %1").arg(root.avmController.roleName(cameraTile.index))
							: qsTr("No USB cameras found")
						color: "#CBD5E1"
					}

					Connections {
						target: root.avmController

						function onAssignmentsChanged() {
							cameraSelector.currentIndex = root.selectorIndexForRole(cameraTile.index)
						}

						function onCamerasChanged() {
							cameraSelector.currentIndex = root.selectorIndexForRole(cameraTile.index)
						}
					}
				}
			}
		}
	}
}
