pragma ComponentBehavior: Bound

import QtQuick
import QtQuick.Controls
import QtQuick.Layouts
import QtMultimedia

Page {
	id: root

	padding: 12

	MediaDevices {
		id: mediaDevices
	}

	ListModel {
		id: cameraOptionsModel
	}

	readonly property int preferredPixelCount: 640 * 480

	function refreshCameraOptions() {
		cameraOptionsModel.clear()
		cameraOptionsModel.append({
			"description": qsTr("No camera"),
			"deviceIndex": -1
		})

		for (let deviceIndex = 0; deviceIndex < mediaDevices.videoInputs.length; ++deviceIndex) {
			cameraOptionsModel.append({
				"description": mediaDevices.videoInputs[deviceIndex].description,
				"deviceIndex": deviceIndex
			})
		}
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

        console.log(`Camera ${cameraDevice.description}: selected format ${preferredFormat.resolution.width}x${preferredFormat.resolution.height}, preferred area ${preferredArea}, smallest format ${smallestFormat.resolution.width}x${smallestFormat.resolution.height}`)

		return preferredFormat !== null ? preferredFormat : smallestFormat
	}

	Component.onCompleted: refreshCameraOptions()

	Connections {
		target: mediaDevices

		function onVideoInputsChanged() {
			root.refreshCameraOptions()
		}
	}

	GridLayout {
		anchors.fill: parent
		columns: 2
		rowSpacing: 12
		columnSpacing: 12

		Repeater {
			model: 4

			Rectangle {
				id: cameraTile

				required property int index
				readonly property int selectedDeviceIndex: cameraSelector.currentIndex >= 0
					&& cameraSelector.currentIndex < cameraOptionsModel.count
					? cameraOptionsModel.get(cameraSelector.currentIndex).deviceIndex
					: -1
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
							text: qsTr("View %1").arg(cameraTile.index + 1)
							color: "white"
							font.bold: true
						}

						ComboBox {
							id: cameraSelector

							Layout.fillWidth: true
							model: cameraOptionsModel
							textRole: "description"
							currentIndex: 0
							enabled: count > 1
							displayText: currentText
						}
					}
				}

				Label {
					anchors.centerIn: parent
					visible: cameraTile.selectedCameraDevice === null
					text: mediaDevices.videoInputs.length > 0
						? qsTr("Select a camera")
						: qsTr("No USB cameras found")
					color: "#CBD5E1"
				}
			}
		}
	}
}
