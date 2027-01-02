# Module 2 simulation (Gazebo Harmonic + PX4 v1.16)

Forest-fire aerial sensing world for Module 2. Students use `./module2`;
the course website pages "Module 2 Meeting 1" to "Module 2 Meeting 4" list every command and step. Files under `tools/` are TA generators.

## TA development machine (Ubuntu 22.04 host)

Everything runs in an Ubuntu 24.04 distrobox container `module2sim`; the course laptops with 22.04 get the same one
(`setup/container_2204.sh`, run by `setup/install_all.sh`). `./module2` goes into the container by itself (first lines of the launcher);
for other commands, such as `gz` or the `tools/`, go in by hand:

```bash
distrobox enter module2sim
cd /home/srijan/Repos/Autonomous-Aerial-Sensing-ME-4080-8243/module2/sim
```
On this machine the container's home is `~/m2sim-home` (on the laptops `~/module2-home`), and `~/m2sim-home/px4-module2` links to
`~/px4-module2`. The PX4 of the container is `~/px4-module2/PX4-Autopilot`, seen from inside.

QGroundControl 5.0.8: always start it with `./module2 start_qgc`. The program is in `qgc/` (not in git, 181 MB); the
first time it is copied from the home or Downloads folder, or downloaded, and its checksum is checked. Before each
start `scripts/qgc_settings.py` sets the flight view (table `FLIGHT_VIEW`), metres, the camera video and the map position (launch pad); everything
else in QGroundControl's settings stays, e.g. the calibration. For a transmitter on USB the launcher sets
`SDL_GAMECONTROLLERCONFIG`; without it the throttle has no lower half and the calibration gets stuck.
It connects automatically (UDP 14550). Run only one.

`./module2` runs Gazebo on the NVIDIA card when there is one (`use_nvidia` in the launcher, section 2); a plain
`gz sim` on this machine uses the Intel graphics. Run one simulation at a time.

## Install and check (course laptops)

```bash
bash setup/install_all.sh      # everything, 20 min to 1 h; run again if it stops. Steps before and after: setup/LAPTOP_SETUP.md
./module2 check                # does what the students do in Meetings 1-4, only shorter (about 6 min); ends with READY or NOT READY
./module2 check --quick        # only the installation, opens nothing
```

`scripts/check.py` refuses to start while a Gazebo, PX4 or QGroundControl is running, because the launcher stops every simulation on the
computer. It writes only to `logs/check/` (report, pictures, messages) and puts the students' class quad back as it was. When a command,
topic or file name of a meeting changes, change it there too.

## Commands (Meeting 1)

| Command | What it does |
|---|---|
| `./module2 new_world` | Gazebo window with the `empty` world, to build and save a scene |
| `./module2 open_world NAME` | Gazebo window with a supplied or saved world (`G2/my_scene` = `worlds/saved/G2/my_scene.sdf`). Without a name it lists them. Saved worlds get `model://` links when the window closes |
| `./module2 start_px4` | PX4 (in this terminal) for the drone added from the Model library |
| `./module2 start_qgc` | QGroundControl with the class settings (flight view, units, video, map position, missions, transmitter) |
| `./module2 start_sim [NAME]` | Gazebo + drone on the pad + PX4. Default `forest` |
| `./module2 fly_square` | Script: take off, square, land (`--alt`, `--side`) |
| `./module2 view_follow [near\|far\|top]`, `./module2 view_free` | Gazebo view follows the drone (default near) / released |
| `./module2 stop_all` | Stop scripts, PX4 and Gazebo (every one on the machine) |
| `./module2 help` | List the commands |

`new_world`, `open_world` and `start_sim` stop any running Gazebo/PX4 before starting, so test only when no one else's sim runs.
`scripts/hover_fire.py` and `scripts/gimbal.py` are kept without a command of their own; the earlier full
launcher that used them is in git history (commit dd0a1e2).

## Worlds and models

- `worlds/empty.sdf` – sky, sun and GPS origin only (start of the Meeting 1 build-it-yourself exercise)
- `worlds/forest.sdf` – terrain (800 m x 800 m, flat 340 m core), 550 trees, launch pad at (0, 0)
- `worlds/forest_fire.sdf` – forest + fire and smoke plume at 90 m E, 130 m N (plume drifts toward 60°)
- `worlds/saved/G1` … `G4` – worlds saved by the student groups, one folder per group; `GTA` – TA test worlds (not in git)
- Model library for students: `module2_terrain` (add first), `module2_launch_pad`, `module2_fire`, `pine_tree`, `oak_tree`, `forest_patch_pine`, `forest_patch_mixed`, `forest_patch_large`
- Location of the launch pad: 44°43'33.8"N 93°02'54.5"W (44.726056, -93.048472), near Rosemount, MN, 283 m above sea level.
  Set in `tools/make_world.py` (`LAT, LON, ELEV`); then run that file, `make_plume.py` and `make_missions.py`.
  Worlds and missions saved before such a change keep the old location

Regenerate after changing settings (inside the container):
`python3 tools/make_terrain.py && python3 tools/make_models.py && python3 tools/make_fire.py && python3 tools/make_world.py`
(`make_models.py` needs the two Fuel tree models downloaded once; see its docstring.)

## Cameras (Meeting 2)

```bash
./module2 open_world forest --panels    # --panels: also show the Cameras and Smoke panels (also for start_sim)
./module2 view_camera top               # live picture in its own window: drone (default), top, side, follow
```

- Fixed cameras: Model library → `module2_camera_top` (looks down, north up) and `module2_camera_side` (looks
  north). For the smoke at 90, 130: top at 145, 130, 190; side at 145, 10, 45. The drone camera is the one on `x500_gimbal`.
- Panel **Cameras**: field of view, tilt, pan (at once), picture size (restarts that camera), marker above the drone. ↺ puts one
  setting back to the value the camera came with. While the world is paused the picture stays as it is.
  The marker comes on with the first fixed camera; the drone's own camera does not show it.
- `follow`: a camera the plugin adds to every drone (`UpdateFollow` in `Cameras.cc`), level, behind it, always looking at it. Places
  as `view_follow`: near (default), far, top, chosen in the panel. It shows the marker only in far and top.
- `gimbal` (PX4 folder) dropped into a world with a plain `x500` attaches itself to the drone. PX4 does not
  control that gimbal; the panel does.
- QGroundControl shows the drone camera only at 1280x720. At another size its video pauses (PX4's video plugin
  would read past the end of a smaller image), and it continues when the size is back.
- Code: `plugins/cameras` (`Cameras.cc` settings and marker, `Attach.cc` parts on the drone; loaded for every world by
  `config/server.config`), `plugins/camera_panel`, and `plugins/window_title` (heading of the live windows). Topics `/module2/cameras/state` and `/module2/cameras/settings`
  (`gz.msgs.Param`). With PX4 running, gimbal angles go to PX4 as MAVLink on UDP 14280.

## PM sensor, smoke, recording and surveys (Meeting 2)

```bash
./module2 open_world forest --panels    # then add x500_gimbal, module2_pm_sensor, module2_plume; ./module2 start_px4
./module2 start_sim smoke_plume --panels   # or: all of it already in place
./module2 view_pm                       # live readings, http://localhost:8765
./module2 record_all G2 --name steady   # record in the background (group required: G1–G4, GTA)
./module2 survey                        # flies across the smoke set in the panel; puts a moved fire back
./module2 stop_record                   # → recordings/G2/<date-time>_steady/ (not in git)
./module2 pm_path G2                    # path coloured by the reading → pm_path.png in that folder
./module2 pm_map G2                     # measured map next to the true smoke → pm_map.png
```

- `module2_pm_sensor` and `module2_plume` may be added in any order and clicked anywhere: the sensor attaches to the
  first model named `x500…`, the plume goes to its source (90, 130). Without smoke the sensor reads clean air.
- `record_camera`, `record_pm`, `record_all`: `--rate` (0.1–10, default 1/s), `--duration`, `--name`; with pictures
  `--camera top` or `--camera top,side` (default: all cameras) and `--size 640x360`. One recording at a time; `stop_record`
  stops all of it. Pictures: `images/<camera>/`. `record_all` also writes `data.csv`
  (time, PX4 position, lat/lon, altitude, attitude, camera angles, reading, picture name), `data_settings.json` (smoke
  and sensor settings, with every change) and `survey_plan.json`.
- `survey`: 8 m/s, lines 10 m apart, 25 m up (`--speed` 1–12, `--spacing`, `--alt`, `--x`, `--y`, `--lines`). Turns
  before the corners and raises PX4's acceleration and jerk limits on the lines only (`AGILE` in `scripts/pm_survey.py`),
  then restores them. `steady` and `changing` reset the smoke but keep the sensor's settings.
- `pm_path` and `pm_map`: `--recording steady` picks a flight by the end of its folder name.

## Missions, stitching and overlay (Meeting 3)

```bash
./module2 start_qgc                     # its Open window starts in missions/ (supplied plans, write-protected)
./module2 stitch G2                     # photos of the newest high flight → stitched.jpg (20 cm per pixel), how_stitched.jpg and the video stitching.webm, 10 s
./module2 overlay G2                    # PM readings of the newest north-south low flight on it → pm_overlay.png (--lines ew: east-west flight; both: both in one map)
```

- The groups save their own plans in `missions/saved/G1` … `G4` (`GTA`: not in git). In QGroundControl's Save window: open the folder
  first, then type the name; otherwise Save does nothing.
- Plans: `example_waypoints` (6 waypoints, 25–45 m), `low_north_south`, `low_east_west` (25 m, camera forward),
  `high_camera_down` (80 m, camera down) and `camera_down_50m` (same route at 50 m, for a field of view of 60°, optional flight). `tools/make_missions.py` writes them from `config/scenario.json`.
- `scripts/survey_track.py` finds the survey lines in a recording from the flight path itself, so `pm_map`, `stitch` and `overlay`
  work for any mission flown on straight lines. Several recordings: the newest that fits; `--recording`, `--high`, `--low` choose others.
- `stitch` places each photo by position, height and attitude (camera tilt includes the drone's pitch and roll); no feature matching.
  `scripts/stitch_video.py` makes the video (GStreamer, VP8); without GStreamer, `stitch` only saves the two pictures.
  `overlay` draws each reading where the drone was one response time (1 s) earlier.
- `run_px4` starts PX4 with quicker limits (acceleration, descent 3 m/s, return height 30 m), so flights take less class time.
- Checked Dec 28: smoke axis in the photos and in the PM map 1 m apart on average.

## The class drone (Meeting 4)

```bash
./module2_drone                         # small launch file: smoke scene, one drone, QGroundControl, PX4 (starts with the x500)
./module2 start_sim smoke_plume --panels --drone class_quad_gimbal     # everything in place, one command
./module2 check_drone                   # course team: do the running PX4 and Gazebo use the values in the drone's files? OK or WRONG for each value
./module2 build_drone                   # course team: write the drone's files again after a change in drones/class_quad.json (--check: write nothing)
```

- The drone is two files: `models/class_quad/model.sdf` for Gazebo and `drones/22001_gz_class_quad` (airframe) for PX4. Gazebo finds the
  model by its folder name. PX4 finds the airframe by its number, and only in its own folder, so it needs a copy there:
  `cp drones/22001_gz_class_quad ~/px4-module2/PX4-Autopilot/build/px4_sitl_default/etc/init.d-posix/airframes/`.
  The large launcher `./module2` makes this copy by itself.
- `module2_drone` has the two names at the top: `DRONE` and `AIRFRAME`. The groups work in a copy, `module2_drone_G2` (not in git).
  With `DRONE=class_quad` and `AIRFRAME=4019` the link is missing on purpose: the motors stop at 1000 rad/s and the drone stays on the pad.
- `models/class_quad_gimbal` is the same drone with gimbal camera and PM sensor as one model. It includes the other three models.
- In class the values are checked by hand: PX4's in QGroundControl (Parameters), Gazebo's in the component inspector (click the drone in the
  Entity Tree), and the motor speed in hover in QGroundControl's flight view. `./module2 check` uses `check_drone` for the same test.
- `module2_drone` deletes PX4's `dataman` file at each start; otherwise PX4 keeps the mission of the last flight and goes on from its end.
- `check_drone` also works for the x500, and in the air: there it compares the motor speed with the speed needed to hover. It reads Gazebo's
  `state` service. `generate_world_sdf`, which "Save world as" uses too, must not be called in flight: the drone loses control and crashes.
- The course team keeps all numbers in one list, `drones/class_quad.json`, each with a `status`: measured / datasheet / estimate.
  `build_drone` writes the two files and `class_quad_gimbal` from it. Change the list, never the files, and commit both.
- 3D model: `tools/read_cad.py` turns the CAD (`drones/cad/`, compressed; 141 MB unpacked) into `models/class_quad/meshes/` and estimates
  inertia and centre of mass. Needs `cadquery-ocp`, `fast-simplification`, `numpy<2.3`; run it again only when the CAD changes.
- The propellers are below the arms, as in the CAD. No Jetson and no ODIN1 on it (the 1.493 kg do not include them). The long legs are only in the
  simulation, to make room for the gimbal camera.
- `gimbal_place` and `pm_sensor_place` in the list say where the parts go; for a `class_quad`, `Attach.cc` reads them from the model.
- The launch pad is 0.1 m high and the drone stands 0.28 m tall, so it starts at z = 0.45. Started lower, it is stuck in the pad and cannot lift off.
- `build_drone` refuses a drone that cannot lift its weight and warns below thrust / weight 1.6.
- `missions/low_out_high_back.plan`: 25 m through the smoke, camera forward, then 80 m above it, camera down. `stitch` uses the rows with
  the camera down; `overlay` makes `pm_overlay_out.png` and `pm_overlay_back.png` from such a flight.

### How the smoke and sensor plugin fits together

| Part | File | Job |
|---|---|---|
| Smoke + sensor plugin | `plugins/pm_sensor/PmSensor.cc` (system `module2::PmSensor`, `libmodule2_pm_sensor.so`), loaded for every world by `config/server.config` | Owns the settings. Moves/turns the plume model, sends the particle emitter its values, runs the changing wind, computes the PM reading at the drone |
| Panel | `plugins/smoke_panel/` (`libModule2SmokePanel.so`) | Gazebo window panel: shows and changes every setting, Load / Save / Reset |
| Settings names and defaults | `scripts/smoke_settings.py` (`DEFAULTS`) | One place for the defaults; settings-file reading/writing; talking to the plugin from Python |
| Terminal tool | `scripts/smoke.py` (`./module2 smoke`) | show, load, save, set, reset |
| Generator | `tools/make_plume.py` | Writes the model and the world, checks the plugin's defaults, and writes `config/smoke_defaults.json` and `config/smoke_examples/` |

Topics: `/module2/smoke/settings` (in, `gz.msgs.Param`: any subset of settings; `reset: true` first
restores the defaults), `/module2/smoke/state` (out, `gz.msgs.Param`, 2 Hz and after each change: all
settings plus `now.direction_deg`, `now.reading`, `now.trail_length_m`, `now.has_smoke`,
`now.has_sensor`, `now.sim_time_s`), `/module2/pm_sensor/count` (`gz.msgs.Double`, count per 0.1 L; header stamp = sim
time, header data `smoke_dir_deg`), `/module2/pm_sensor/count/truth` (`gz.msgs.Float_V` [x, y, z,
mean, direction], only while `pm_sensor.publish_truth` is on). The emitter itself listens on
`/module2/plume/smoke`; only the plugin should write to it, or the sensor no longer matches the smoke.

`new_world`, `open_world` and `start_sim` build our plugins when missing or changed (`build/plugins/lib`; needs
cmake, a C++ compiler, `libgz-sim8-dev`, `libgz-gui8-dev` and Qt 5 dev packages, all installed by
`gz-harmonic` + `setup/install_system.sh`); `./module2 build` forces a rebuild. A build
made when the repo was in another folder is cleared first. For plume worlds `./module2`
adds the panel to the window layout (`gui/smoke_panel.xml` → `logs/.gui_panels.config`); in any
Gazebo window it is also in the plugin menu (⋮, top right) as **Module2SmokePanel**.

### Changing the settings

- **Panel** (right side of the Gazebo window): sliders and number boxes (type a value, Enter).
  A slider sends its value when released. Hover over a name for what it means. **Advanced** next to a heading unfolds
  the settings students do not need in class.
- **Load settings…** = defaults, then every setting in the file (a file may hold only a few).
  **Save settings…** writes all current settings. **Reset** = defaults (the steady plume).
- **Terminal**: `./module2 smoke show`, `./module2 smoke set smoke.flow_direction_deg=60 wind.swing_deg=30`,
  `./module2 smoke load FILE`, `./module2 smoke save FILE`, `./module2 smoke reset`, `./module2 smoke defaults FILE`.
- Nothing is remembered between runs: a new start always begins with the defaults (so a shared
  laptop never keeps the previous group's smoke). Hand out a settings file instead.
- To change the **defaults** themselves: edit `DEFAULTS` in `scripts/smoke_settings.py` and `kSpecs` in `PmSensor.cc`, then
  `python3 tools/make_plume.py` (inside the container) and restart Gazebo.

Settings file (JSON, three groups; names starting with `_` are comments):

```json
{"smoke": {"flow_direction_deg": 60, "color": "#d8d8d8"},
 "wind": {"swing_deg": 30},
 "pm_sensor": {"noise": 0.8}}
```

All settings change live. Defaults = the steady plume used for the Dec 19 checks.

| Name | Default | Range | Meaning |
|---|---|---|---|
| `smoke.on` | true | | smoke on/off (the fire stays) |
| `smoke.source_east_m`, `smoke.source_north_m` | 90, 130 | ±165 | fire and smoke source (launch pad at 0, 0; the terrain is flat within ±170 m) |
| `smoke.flow_direction_deg` | 90 | 0–360 | compass direction the smoke flows toward; the plume turns there at `wind.turn_rate_dps` |
| `smoke.rise_angle_deg` | 15 | 0–80 | plume above the ground |
| `smoke.dispersal_time_s` | 32 | 2–300 | puff lifetime; trail length ≈ speed × 8/7 × time (128 m) |
| `smoke.speed_mps` | 3.5 | 0.2–30 | smoke speed; puffs 6/7–8/7 of it (3.0–4.0 m/s) |
| `smoke.spreading_mps` | 0.9 | 0–10 | puff growth, so how fast the plume widens |
| `smoke.source_width_m` | 8 | 0.5–60 | width of the area the smoke starts from |
| `smoke.puff_size_m` | 9 | 0.5–40 | puff size at the start |
| `smoke.density_per_s` | 14 | 0.5–100 | puffs per second: how the smoke LOOKS only (not the reading) |
| `smoke.color` | `#66615c` | `#rrggbb` | smoke colour (flame at the base, lighter and fading downwind) |
| `wind.swing_deg` | 0 | 0–90 | direction swings 0 → + → 0 → − → 0 (+ = counter-clockwise from above) |
| `wind.swing_period_s` | 120 | 5–3600 | one full swing |
| `wind.wander_deg` | 0 | 0–45 | smooth random wander (1 sigma), Ornstein–Uhlenbeck |
| `wind.wander_time_s` | 10 | 0.5–600 | wander time scale |
| `wind.turn_rate_dps` | 3 | 0.1–180 | turn speed to a new flow direction |
| `pm_sensor.noise` | 0.4 | 0–1 | noise knob, see below |
| `pm_sensor.rate_hz` | 1 | 0.1–20 | readings per second |
| `pm_sensor.response_time_s` | 1 | 0–30 | first-order lag (63 % time) |
| `pm_sensor.background_count` | 150 | | clean-air count |
| `pm_sensor.peak_count` | 60000 | | mean count on the plume axis at the source |
| `pm_sensor.saturation_count` | 65535 | | highest reading |
| `pm_sensor.seed` | 0 | | 0 = different noise every run, else repeatable |
| `pm_sensor.publish_truth` | false | | publish `/module2/pm_sensor/count/truth` (`./module2 pm --truth` turns it on) |

**Noise model** (simple on purpose): `reading = lagged mean + Gaussian noise`,
`sigma = sqrt((0.40 n × value)^2 + (70 n)^2)` with `n = pm_sensor.noise`, rounded and clipped
to 0 … saturation. n = 0.4: 16 % of the reading + 28 counts (≈ the old "medium"; old "low" ≈
0.13, "high" ≈ 0.87).

**Changing wind.** The plugin turns the whole plume model about the fire (vertical axis):
`direction(t) = flow direction − swing × sin(2πt/period) − wander(t)`. Gazebo particles keep
the direction they were released with, so the plume bends: the tail shows where the wind was
20–30 s earlier (a "ballistic puff" model; in real air all the smoke would move with the current
wind). The sensor follows the same rule: it keeps the last ~40 s of source positions and
directions, and the plume axis is the curve through the puff centres
(`plume_model.mean_count_curved` is the Python copy). With a changing wind the measured map is a
set of snapshots, so `./module2 pm_map` compares it with the ground truth *when the drone passed each
point* and with the ground truth *averaged over the survey*.

### Commands

| Command | What it does |
|---|---|
| `./module2 start_sim smoke_plume [--settings F]` | World + drone + PX4, panel included; optional settings file loaded once the world runs (`./module2 open_world smoke_plume` = without drone/PX4) |
| `./module2 smoke …` | Settings from the terminal (above) |
| `./module2 pm [--truth]` | Log the sensor with **PX4's estimated position** (MAVLink `LOCAL_POSITION_NED` on its own PX4 link, UDP 14560 + instance, so QGC and the flight scripts are not disturbed). `--pad X Y Z` if the drone did not start at 0 0 0 |
| `./module2 plume_pass` | Script: one pass across the plume, 60 m downwind at the centreline height, 3 m/s, then RTL (follows the current source, direction and rise angle) |
| `./module2 pm_live` | Live view in the browser (<http://localhost:8765>): reading, reading over time, map of readings over the ground-truth smoke now (it moves with a changing wind). `--csv FILE` replays a log |
| `./module2 pm_map [--gif]` | After a survey: track + readings, measured map (Gaussian-weighted, 3 m), ground truth at the survey altitude, reading over time, comparison numbers → `logs/pm_map_*.png` |
| `./module2 pm_ref [--noise N]` | TA check: the same sensor in Python (`scripts/pm_sensor.py`, Gazebo true position, straight plume with the simulation's settings) → `logs/pmref_*.csv` |

Logs: `logs/pm_<world>_<time>.csv` (`time_s, x_east_m, y_north_m, z_up_m, count_per_0p1L,
smoke_dir_deg` [+ `gt_x_east_m, gt_y_north_m, gt_z_up_m, mean_count` with `--truth`]) and
`logs/pm_<world>_<time>_settings.json` (settings at the start and after every change).
`pm_map` / `pm_live` draw the ground truth from these, so a map always uses the smoke that was
flown. Older logs without the settings file use the defaults.

`./module2 pm` + `./module2 pm_live` log and show the sensor without a group folder (`logs/`); `./module2 pm_map` without a group maps that log.

Because the plume rises at 15°, a survey at one altitude meets only the part of the plume at that
height (at 25 m: x ≈ 137–197, about 60 m of smoke trail).

### Checks

- Dec 19 2026 (steady plume, plugin): noise off → plugin mean = `plume_model.py` within 0.2 %,
  plugin vs Python reference sensor correlation 0.9997 on a plume pass; PX4 estimate vs Gazebo
  truth 0.4 m mean (0.7 m max) horizontally, 0.05 m vertically. Full survey through the plugin +
  `./module2 pm` (medium noise): 545 readings, correlation 0.89, map peak 5.0 m from the true peak,
  IoU 0.78.
- Dec 20 (changing wind ±30°/120 s + 5° wander, area y 70–190): plugin vs Python curved model
  correlation 0.996; reading vs true value at that time 0.93; map vs ground truth when the drone
  passed: peaks 1.4 m apart, IoU 0.60; vs the survey average: 52 m, IoU 0.55.
- Dec 21 (settings + panel): non-default smoke (source, direction, rise, dispersal, speed,
  spreading, width, puff size, peak, background) → plugin = Python model at 25 probe points (largest
  difference 0.00 %); noise knob 0.4: sd 36.9 measured over 800 readings (36.9 expected); every
  emitter setting and the colour change live in the Gazebo window (screenshots); panel Load /
  Save / Reset tested; settings file round trip (save → load) identical.
  Full survey with PX4 (`swinging_wind.json` loaded, default area found from the live settings,
  `./module2 pm --truth`, `./module2 pm_live`, `./module2 pm_map`; log `pm_m2_plume_20261221-111917`): 545
  readings on the lines, reading vs true value 0.92; map vs ground truth when the drone passed:
  peaks 10.4 m apart, IoU 0.54; vs the survey average: 6.7 m, IoU 0.56. After a sudden direction
  change the Gazebo window shows new smoke within ~2 s; the bulk of a swinging plume shows the
  direction of ~20 s earlier (puff travel time), as expected.

Plume model (`scripts/plume_model.py`, same maths as the plugin): Gaussian cross-section around
the plume axis, `sigma = (b + k d(t)) / 2` from the emitter box half-width `b` and particle size
`d(t)`, with `k = 0.25` measured so that 2 sigma = visible smoke edge (checked in screenshots with
marker balls; near the far end the visible edge closes in with the same fade as the
concentration); centreline value falls as `1/sigma^2`, fades out near the plume end. Values are
illustrative (shape of a Plantower PMS5003).

### Troubleshooting

- **No panel**: `./module2 build` and check the output; then restart with `./module2 start_sim smoke_plume`. By hand:
  `export GZ_GUI_PLUGIN_PATH=$PWD/build/plugins/lib` before `gz sim`, then ⋮ → Module2SmokePanel.
- **Panel says "No simulation running"**: press play; if it stays, the plugin did not load (`logs/gazebo.log`: look for `[module2 smoke]`; `GZ_SIM_SYSTEM_PLUGIN_PATH` must include
  `build/plugins/lib`).
- **PM reading "–"**: no `module2_pm_sensor` in the world.
- **`./module2 smoke` says nothing is running**: start the world first. It talks to a Gazebo on the
  same computer started with the same settings (`./module2` sets them; by hand, `export GZ_IP=127.0.0.1`).

## Known limits

- The plume is a visual particle model; Gazebo wind does not move it. "Wind" = the emitter
  direction and rise angle; a changing direction bends the plume like ballistic puffs, not like
  real air (smoke already released does not turn with the wind).
- Tree models: Gazebo Fuel (OpenRobotics, Louise Poubel). Check the Fuel license before public hosting.
