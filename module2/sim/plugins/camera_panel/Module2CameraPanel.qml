// Module 2 – "Cameras" panel (see Module2CameraPanel.hh).
import QtQuick 2.15
import QtQuick.Controls 2.15
import QtQuick.Layouts 1.15

ColumnLayout {
  id: root
  Layout.minimumWidth: 380
  Layout.minimumHeight: 400
  anchors.fill: parent
  anchors.margins: 6
  spacing: 4

  readonly property var st: Module2CameraPanel.st
  readonly property var cams: Module2CameraPanel.cameras
  property string cam: ""                      // the camera shown in the panel
  readonly property bool onDrone: cam === "drone"
  readonly property bool follow: cam === "follow"       // always looks at the drone: no tilt and pan

  // keep the chosen camera when others are added or deleted
  onCamsChanged: {
    if (cams.indexOf(cam) < 0) cam = cams.length ? cams[0] : ""
    pick.currentIndex = cams.indexOf(cam)
  }

  // Small button at the end of a row: this setting back to its start value
  component ResetButton: ToolButton {
    property string what                       // the start value, for the tooltip
    text: "↺"
    font.pixelSize: 18
    Layout.preferredWidth: 30
    Layout.preferredHeight: 30
    ToolTip.visible: hovered; ToolTip.delay: 400
    ToolTip.text: "Back to " + what
  }

  component NumRow: RowLayout {
    id: row
    property string key
    property string label
    property string hint
    property real from: 0
    property real to: 100
    Layout.fillWidth: true
    spacing: 4
    function send(v) { Module2CameraPanel.set(root.cam + "." + key, v) }
    function refresh() {
      var v = root.st[root.cam + "." + key]
      if (v === undefined) return
      if (!box.activeFocus) box.text = Number(v).toFixed(0)
      if (!sl.pressed) sl.value = v
    }
    Connections { target: Module2CameraPanel; function onStChanged() { row.refresh() } }
    Connections { target: root; function onCamChanged() { row.refresh() } }
    Label {
      text: row.label
      Layout.preferredWidth: 100
      HoverHandler { id: hov }
      ToolTip.visible: hov.hovered; ToolTip.text: row.hint; ToolTip.delay: 400
    }
    Slider {
      id: sl
      Layout.fillWidth: true
      from: row.from; to: row.to; stepSize: 1
      // The picture follows while you drag. Only the drone's gimbal waits for the end: PX4 turns it.
      onMoved: {
        box.text = value.toFixed(0)
        if ((row.key === "fov_deg" || !root.onDrone) && !live.running) live.start()
      }
      onPressedChanged: if (!pressed) { live.stop(); row.send(value) }
      Timer { id: live; interval: 100; onTriggered: row.send(sl.value) }
    }
    TextField {
      id: box
      Layout.preferredWidth: 60
      selectByMouse: true
      horizontalAlignment: Text.AlignRight
      validator: DoubleValidator {}
      onEditingFinished: { row.send(Number(text)); focus = false }
    }
    Label { text: "°"; Layout.preferredWidth: 14 }
    ResetButton {
      readonly property var start: root.st[root.cam + "." + row.key + "_default"]
      what: Number(start).toFixed(0) + "°"
      onClicked: if (start !== undefined) { box.focus = false; row.send(start) }
    }
  }

  Label {
    visible: root.cam === ""
    Layout.fillWidth: true
    wrapMode: Text.WordWrap
    color: "#b03a2e"
    text: "No camera in the world yet. Add one from the Model library (module2_camera_top, " +
          "module2_camera_side) or add the drone, and press play."
  }

  RowLayout {
    visible: root.cam !== ""
    Layout.fillWidth: true
    Label { text: "Camera"; font.bold: true; Layout.preferredWidth: 100 }
    ComboBox {
      id: pick
      Layout.fillWidth: true
      model: root.cams
      onActivated: root.cam = currentText
    }
  }
  ColumnLayout {
    visible: root.cam !== ""
    Layout.fillWidth: true
    spacing: 0
    NumRow { key: "fov_deg"; label: "Field of view"; from: 10; to: 120
             hint: "How wide the camera sees, left to right. Small = zoomed in" }
    RowLayout {
      visible: root.follow
      Layout.fillWidth: true
      Label {
        text: "View"; Layout.preferredWidth: 100
        HoverHandler { id: vhov }
        ToolTip.visible: vhov.hovered; ToolTip.delay: 400
        ToolTip.text: "Where the camera flies. near: 6 m behind the drone, 3 m above. " +
                      "far: 30 m behind, 15 m above. top: 40 m above"
      }
      ComboBox {
        id: view
        Layout.fillWidth: true
        model: ["near", "far", "top"]
        displayText: root.st[root.cam + ".view"] || ""
        onActivated: Module2CameraPanel.set(root.cam + ".view", currentText)
        Connections {                      // the list marks the view in use
          target: Module2CameraPanel
          function onStChanged() { if (!view.popup.visible) view.currentIndex = view.model.indexOf(view.displayText) }
        }
      }
      ResetButton {
        what: root.st[root.cam + ".view_default"] || ""
        onClicked: if (what !== "") Module2CameraPanel.set(root.cam + ".view", what)
      }
    }
    NumRow { visible: !root.follow; key: "tilt_deg"; label: "Tilt"; from: -90; to: root.onDrone ? 45 : 90
             hint: "0 = level, -90 = straight down" }
    NumRow { visible: !root.follow; key: "pan_deg"; label: "Pan"; from: root.onDrone ? -180 : 0; to: root.onDrone ? 180 : 360
             hint: root.onDrone ? "From the drone's nose: positive = right"
                                : "Compass direction the camera looks: 0 north, 90 east" }
    RowLayout {
      Layout.fillWidth: true
      Label {
        text: "Picture size"; Layout.preferredWidth: 100
        HoverHandler { id: shov }
        ToolTip.visible: shov.hovered; ToolTip.delay: 400
        ToolTip.text: root.onDrone
          ? "Restarts the camera. Open its live window again afterwards. QGroundControl shows video only at 1280x720"
          : "Restarts this camera: the picture stops for a moment"
      }
      ComboBox {
        id: size
        Layout.fillWidth: true
        model: ["640x360", "1280x720", "1920x1080"]
        displayText: root.st[root.cam + ".size"] || ""
        onActivated: Module2CameraPanel.set(root.cam + ".size", currentText)
        Connections {                      // the list marks the size in use
          target: Module2CameraPanel
          function onStChanged() { if (!size.popup.visible) size.currentIndex = size.model.indexOf(size.displayText) }
        }
      }
      ResetButton {
        what: root.st[root.cam + ".size_default"] || ""
        onClicked: if (what !== "") Module2CameraPanel.set(root.cam + ".size", what)
      }
    }
  }
  RowLayout {
    Layout.fillWidth: true
    Label { text: "Marker above the drone"; Layout.fillWidth: true }
    Switch {
      id: mark
      onToggled: Module2CameraPanel.set("marker.on", checked)
      Connections { target: Module2CameraPanel
                    function onStChanged() { mark.checked = root.st["marker.on"] === true } }
    }
  }
  Label {
    visible: root.cam !== ""
    Layout.fillWidth: true
    font.pixelSize: 11
    color: "#555"
    text: "Live picture in its own window:  ./module2 view_camera " + root.cam
  }
  Item { Layout.fillHeight: true }
}
