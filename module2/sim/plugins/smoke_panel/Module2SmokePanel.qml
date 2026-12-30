// Module 2 – "Smoke and PM sensor" panel (see Module2SmokePanel.hh).
import QtQuick 2.15
import QtQuick.Controls 2.15
import QtQuick.Layouts 1.15
import QtQuick.Dialogs 1.3

ColumnLayout {
  id: root
  Layout.minimumWidth: 380
  Layout.minimumHeight: 700
  anchors.fill: parent
  anchors.margins: 6
  spacing: 4

  readonly property var st: Module2SmokePanel.st
  property int lastCount: -1
  property bool live: false
  readonly property int labelWidth: 132

  function num(key) { var v = st[key]; return v === undefined ? 0 : Number(v) }
  function fmt(key, dec) { return st[key] === undefined ? "" : num(key).toFixed(dec) }
  function cardinal(d) {
    var n = ["N", "NE", "E", "SE", "S", "SW", "W", "NW"]
    return n[Math.round(((d % 360) + 360) % 360 / 45) % 8]
  }
  function grouped(x) { return Math.round(x).toString().replace(/\B(?=(\d{3})+(?!\d))/g, ",") }

  // "connected" = a state message arrived in the last 2 s
  Timer {
    interval: 2000; running: true; repeat: true; triggeredOnStart: true
    onTriggered: { root.live = Module2SmokePanel.count !== root.lastCount; root.lastCount = Module2SmokePanel.count }
  }

  // ---------- one numeric setting: label, slider, number box, unit ----------
  component NumRow: RowLayout {
    id: row
    property string key
    property string label
    property string hint
    property real from: 0
    property real to: 100
    property real step: 1
    property int decimals: 0
    property string unit: ""
    property bool slider: true
    Layout.fillWidth: true
    spacing: 4
    function refresh() {
      if (!box.activeFocus) box.text = root.fmt(key, decimals)
      if (!sl.pressed) sl.value = root.num(key)
    }
    Component.onCompleted: refresh()
    Connections { target: Module2SmokePanel; function onStChanged() { row.refresh() } }
    Label {
      text: row.label
      Layout.preferredWidth: root.labelWidth
      elide: Text.ElideRight
      HoverHandler { id: hov }
      ToolTip.visible: hov.hovered && row.hint !== ""
      ToolTip.text: row.hint
      ToolTip.delay: 400
    }
    Slider {
      id: sl
      visible: row.slider
      Layout.fillWidth: true
      from: row.from; to: row.to; stepSize: row.step
      onPressedChanged: if (!pressed) Module2SmokePanel.set(row.key, value)
      onMoved: box.text = value.toFixed(row.decimals)
    }
    Item { visible: !row.slider; Layout.fillWidth: true }
    TextField {
      id: box
      Layout.preferredWidth: 72
      selectByMouse: true
      horizontalAlignment: Text.AlignRight
      validator: DoubleValidator {}
      onEditingFinished: { Module2SmokePanel.set(row.key, Number(text)); focus = false }
    }
    Label { text: row.unit; Layout.preferredWidth: 30; font.pixelSize: 11 }
  }

  // ---------- one on/off setting ----------
  component BoolRow: RowLayout {
    id: brow
    property string key
    property string label
    property string hint
    Layout.fillWidth: true
    Connections { target: Module2SmokePanel; function onStChanged() { sw.checked = root.st[brow.key] === true } }
    Label {
      text: brow.label
      Layout.fillWidth: true
      HoverHandler { id: bhov }
      ToolTip.visible: bhov.hovered && brow.hint !== ""
      ToolTip.text: brow.hint
      ToolTip.delay: 400
    }
    Switch { id: sw; onToggled: Module2SmokePanel.set(brow.key, checked) }
  }

  // Section title, with a button that shows or hides the advanced settings of that section
  component Section: RowLayout {
    property alias text: title.text
    property alias open: more.checked
    Layout.fillWidth: true
    Layout.topMargin: 6
    Label { id: title; font.bold: true; font.pixelSize: 14; Layout.fillWidth: true }
    Button {
      id: more
      checkable: true
      flat: true
      font.pixelSize: 11
      text: checked ? "Hide advanced ▴" : "Advanced ▾"
    }
  }
  component Advanced: ColumnLayout {
    Layout.fillWidth: true
    spacing: 0
  }

  // ---------- top: what is happening now + file buttons ----------
  Label {
    Layout.fillWidth: true
    wrapMode: Text.WordWrap
    color: root.live ? palette.text : "#b03a2e"
    text: !root.live ? "No simulation running, or it is paused (press play)."
      : (root.st["now.has_smoke"]
          ? "Smoke now toward <b>" + root.num("now.direction_deg").toFixed(0) + "° (" +
            root.cardinal(root.num("now.direction_deg")) + ")</b> · trail ≈ " +
            root.num("now.trail_length_m").toFixed(0) + " m"
          : "No smoke plume yet: add <b>module2_plume</b> from the Model library") + "<br>" +
        (root.st["now.has_sensor"]
          ? "PM reading: <b>" + (root.num("now.reading") >= 0 ? root.grouped(root.num("now.reading")) : "–") + "</b> per 0.1 L"
          : "No PM sensor yet: add <b>module2_pm_sensor</b> from the Model library")
  }
  RowLayout {
    Layout.fillWidth: true
    Button { text: "Load settings…"; onClicked: Module2SmokePanel.pickLoad()
             Layout.fillWidth: true }
    Button { text: "Save settings…"; onClicked: Module2SmokePanel.pickSave()
             Layout.fillWidth: true }
    Button {
      text: "Reset"
      onClicked: Module2SmokePanel.reset()
      ToolTip.visible: hovered; ToolTip.text: "All settings back to the defaults (the steady plume)"
    }
  }
  Label {
    Layout.fillWidth: true
    visible: text !== ""
    text: Module2SmokePanel.status
    wrapMode: Text.WordWrap
    font.pixelSize: 11
    color: "#555"
  }

  ColorDialog {
    id: colorDlg
    title: "Smoke colour"
    onAccepted: Module2SmokePanel.set("smoke.color", color.toString())
  }

  // ---------- all settings ----------
  ScrollView {
    id: scroll
    Layout.fillWidth: true
    Layout.fillHeight: true
    clip: true
    contentWidth: availableWidth

    ColumnLayout {
      width: scroll.availableWidth
      spacing: 0

      Section { id: smokeSec; text: "Smoke" }
      BoolRow { key: "smoke.on"; label: "Smoke on"; hint: "Turn the smoke on or off (the fire stays)" }
      NumRow { key: "smoke.flow_direction_deg"; label: "Flow direction"; from: 0; to: 360; unit: "°"
               hint: "Compass direction the smoke flows TOWARD (0 north, 90 east). The plume turns there at the turn speed (advanced)" }
      NumRow { key: "smoke.rise_angle_deg"; label: "Rise angle"; from: 0; to: 80; unit: "°"
               hint: "Angle of the plume above the ground (0 = flat along the ground)" }
      NumRow { key: "smoke.speed_mps"; label: "Smoke speed"; from: 0.5; to: 12; step: 0.1; decimals: 1; unit: "m/s"
               hint: "How fast the smoke travels (about the wind speed); puffs vary ±14 %" }
      NumRow { key: "smoke.dispersal_time_s"; label: "Dispersal time"; from: 5; to: 120; unit: "s"
               hint: "How long a smoke puff lives before it has faded away. Trail length ≈ speed × time" }
      NumRow { key: "smoke.density_per_s"; label: "Density"; from: 1; to: 60; unit: "/s"
               hint: "Puffs released per second. Changes how thick the smoke LOOKS, not the sensor reading" }
      RowLayout {
        Layout.fillWidth: true
        Label { text: "Colour"; Layout.preferredWidth: root.labelWidth }
        Rectangle {
          width: 36; height: 22; radius: 3; border.color: "#888"
          color: root.st["smoke.color"] || "#66615c"
        }
        Repeater {
          model: ["#66615c", "#d8d8d8", "#2b2b2b", "#7a5a3a"]
          delegate: Rectangle {
            width: 18; height: 18; radius: 9; color: modelData; border.color: "#888"
            MouseArea { anchors.fill: parent; onClicked: Module2SmokePanel.set("smoke.color", modelData) }
          }
        }
        Button { text: "Choose…"; onClicked: { colorDlg.color = root.st["smoke.color"] || "#66615c"; colorDlg.open() } }
        Item { Layout.fillWidth: true }
      }
      Advanced {
        visible: smokeSec.open
        NumRow { key: "smoke.source_east_m"; label: "Source east"; from: -165; to: 165; unit: "m"
                 hint: "Fire and smoke source, metres east of the launch pad" }
        NumRow { key: "smoke.source_north_m"; label: "Source north"; from: -165; to: 165; unit: "m"
                 hint: "Fire and smoke source, metres north of the launch pad" }
        NumRow { key: "smoke.source_width_m"; label: "Source width"; from: 1; to: 40; step: 0.5; decimals: 1; unit: "m"
                 hint: "Width of the area the smoke starts from at the fire" }
        NumRow { key: "smoke.spreading_mps"; label: "Spreading"; from: 0; to: 4; step: 0.05; decimals: 2; unit: "m/s"
                 hint: "How fast each puff grows, so how fast the plume widens downwind" }
        NumRow { key: "smoke.puff_size_m"; label: "Puff size"; from: 1; to: 30; step: 0.5; decimals: 1; unit: "m"
                 hint: "Size of each smoke puff when it leaves the fire" }
      }

      Section { id: windSec; text: "Changing wind" }
      NumRow { key: "wind.swing_deg"; label: "Swing ±"; from: 0; to: 90; unit: "°"
               hint: "The smoke direction swings 0 → +swing → 0 → −swing → 0 (0 = steady)" }
      NumRow { key: "wind.swing_period_s"; label: "Swing period"; from: 10; to: 600; step: 5; unit: "s"
               hint: "Time for one full swing" }
      Advanced {
        visible: windSec.open
        NumRow { key: "wind.wander_deg"; label: "Random wander"; from: 0; to: 30; step: 0.5; decimals: 1; unit: "°"
                 hint: "Smooth random changes of the direction on top of the swing (typical size; 0 = none)" }
        NumRow { key: "wind.wander_time_s"; label: "Wander time"; from: 1; to: 120; unit: "s"
                 hint: "How quickly the random wander changes (larger = slower)" }
        NumRow { key: "wind.turn_rate_dps"; label: "Turn speed"; from: 0.5; to: 60; step: 0.5; decimals: 1; unit: "°/s"
                 hint: "How fast the plume turns to a new flow direction" }
      }

      Section { id: pmSec; text: "PM sensor" }
      NumRow { key: "pm_sensor.noise"; label: "Noise"; from: 0; to: 1; step: 0.01; decimals: 2
               hint: "0 = perfect sensor, 1 = very noisy. Standard deviation = √((0.40·noise·reading)² + (70·noise)²)" }
      Label {
        Layout.fillWidth: true
        Layout.leftMargin: root.labelWidth
        font.pixelSize: 11
        color: "#555"
        text: {
          var n = root.num("pm_sensor.noise"), a = 0.40 * n * 1000, b = 70 * n
          return "≈ ±" + Math.sqrt(a * a + b * b).toFixed(0) + " at a reading of 1,000; ±" + b.toFixed(0) + " in clean air"
        }
      }
      NumRow { key: "pm_sensor.response_time_s"; label: "Response time"; from: 0; to: 10; step: 0.1; decimals: 1; unit: "s"
               hint: "Sensor lag: how long the reading takes to follow a change (first-order, 63 %)" }
      Advanced {
        visible: pmSec.open
        NumRow { key: "pm_sensor.rate_hz"; label: "Readings per second"; from: 0.2; to: 10; step: 0.1; decimals: 1; unit: "Hz" }
        NumRow { key: "pm_sensor.background_count"; label: "Clean-air count"; from: 0; to: 2000; step: 10
                 hint: "Reading outside the smoke" }
        NumRow { key: "pm_sensor.peak_count"; label: "Count at source"; from: 1000; to: 200000; step: 1000
                 hint: "Mean reading on the plume centre line at the fire; it falls as the plume widens" }
        NumRow { key: "pm_sensor.saturation_count"; label: "Highest reading"; slider: false
                 hint: "The sensor cannot report more than this" }
        NumRow { key: "pm_sensor.seed"; label: "Random seed"; slider: false
                 hint: "0 = different noise every run; any other number = the same noise every run" }
        BoolRow { key: "pm_sensor.publish_truth"; label: "Publish ground truth"
                  hint: "Also publish the noise-free value and true position on /module2/pm_sensor/count/truth (./module2 pm --truth logs it)" }
      }
      Item { Layout.preferredHeight: 8 }
    }
  }
}
