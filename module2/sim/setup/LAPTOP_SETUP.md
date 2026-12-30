# Module 2 simulation on a course laptop (Ubuntu 24.04 or 22.04)

For: Lenovo Legion 5 15AGP11 (Ryzen AI 7 450, NVIDIA RTX 5060 8 GB, 16 GB RAM, 512 GB SSD), Ubuntu installed directly.
One laptop per group, one simulation at a time. Not yet tested on this laptop: do **one** first, all steps.
Time: about 2 h, mostly downloads and the PX4 build. Needs ~40 GB free disk.

Short version, when Ubuntu, the NVIDIA driver and the repo are there (steps 1 to 3):
```
cd ~/Repos/Autonomous-Aerial-Sensing-ME-4080-8243/module2/sim
bash setup/install_all.sh          # 20 min to 1 h; restart the laptop afterwards
./module2 check                    # about 6 min; the last lines must say READY
```

## Laptops that still have Ubuntu 22.04

The commands are the same. Skip step 1 (only do 1.5 and 1.6), then go on with step 2.
- `bash setup/install_all.sh` sees that it is 22.04. It makes a small Ubuntu 24.04 inside the laptop (the container `module2sim`) and
  installs everything in there. An older Gazebo or ROS 2 on the laptop stays as it is.
- `./module2` goes into the container by itself, so students type exactly what the website says. After a restart of the laptop the
  first command takes a few seconds longer.
- Other commands (`gz ...`, or the manual way of the Meeting 1 page) must be typed inside the container. In every new terminal first:
  `~/.local/bin/distrobox enter module2sim`
- PX4 and the settings of QGroundControl are in `~/module2-home`. The course files stay where they are.
- New hardware needs the newest 22.04 kernel: `sudo apt install linux-generic-hwe-22.04`, restart.
- After an update of the NVIDIA driver: restart the laptop.
- **Later, for 24.04:** best is a new installation (step 1), then all steps. First copy the students' work: `worlds/saved`,
  `missions/saved` and `recordings`. After an upgrade in place: `~/.local/bin/distrobox rm module2sim`, then
  `bash setup/install_all.sh`, and delete `~/module2-home`.
- Without a container, directly on 22.04: `bash setup/install_all.sh --direct`. An older Gazebo must then be removed; the installer asks first.

## 1. Install Ubuntu 24.04

The laptop is new, so use the newest 24.04 image (24.04.4 or later: newer kernel, better support for new hardware).

1. If Windows stays on the laptop (dual boot): save the BitLocker recovery key first, then shrink the Windows partition
   in Disk Management (leave 150 GB or more for Ubuntu).
2. Download the desktop image from https://ubuntu.com/download/desktop (choose **24.04 LTS**, not a newer release: Gazebo
   Harmonic and ROS 2 Jazzy are for 24.04). Write it to a USB stick (balenaEtcher or Rufus).
3. Start from the stick (Lenovo: F12 at power-on). Choose "Try Ubuntu" first and check Wi-Fi, touchpad and sound.
4. Install. Tick **"Install third-party software for graphics and Wi-Fi hardware"**. If it asks for a Secure Boot password,
   choose one: after the restart a blue screen appears → **Enroll MOK** → same password. Without this the NVIDIA driver
   does not load.
5. At the login screen: your name → gear icon (bottom right) → **Ubuntu on Xorg** (the setup tested so far). Ubuntu remembers it.
6. Then:
   ```
   sudo apt update && sudo apt full-upgrade -y && sudo reboot
   ```

## 2. NVIDIA driver, and check that it is used

```
nvidia-smi
```
Good: a table with "GeForce RTX 5060". If the command is missing or finds no card:
```
ubuntu-drivers list                # look for names ending in -open
sudo ubuntu-drivers install        # picks the recommended one
sudo reboot
```
Still no card: install an *open* driver by name, e.g. `sudo apt install nvidia-driver-580-open` (the RTX 50 series does not
work with the older closed type), then reboot.

The laptop has two graphics chips. Check that the NVIDIA card can draw:
```
sudo apt install -y mesa-utils
__NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia glxinfo -B | grep "OpenGL renderer"
```
Good: `NVIDIA GeForce RTX 5060 Laptop GPU`. `./module2` uses the same settings by itself, so nothing else to switch on.

## 3. Get the course repo

```
sudo apt install -y git gh
gh auth login
```
Answer: GitHub.com → HTTPS → Yes → Login with a web browser. Copy the code and paste it in the browser.
```
mkdir -p ~/Repos && cd ~/Repos
gh repo clone srijanpal07/Autonomous-Aerial-Sensing-ME-4080-8243
cd ~/Repos/Autonomous-Aerial-Sensing-ME-4080-8243/module2/sim
```

## 4. (Optional, recommended) Claude Code, for help with the rest

```
curl -fsSL https://claude.ai/install.sh | bash
```
Open a new terminal tab, then:
```
cd ~/Repos/Autonomous-Aerial-Sensing-ME-4080-8243
claude
```
Log in in the browser. First message, e.g.:
"I'm on the course laptop following module2/sim/setup/LAPTOP_SETUP.md, at step 6."

## 5. Install everything

```
cd ~/Repos/Autonomous-Aerial-Sensing-ME-4080-8243/module2/sim
bash setup/install_all.sh
```
It asks for the password once and then works alone, 20 min to 1 h: Gazebo Harmonic, video tools, Terminator, PX4 v1.16.2 (download and
build), Python tools, our Gazebo plugins, the class quad, QGroundControl. If it stops, the last lines say where; run it again and it
continues. All messages: `logs/install.log`. Then restart the laptop.

Terminator is now the terminal that Ctrl+Alt+T opens: Ctrl+Shift+O splits it into top and bottom, Ctrl+Shift+E into left and right,
Ctrl+Shift+T opens a tab.

For class, so that the laptop is fast and does not go dark during a flight (always plugged in):
```
powerprofilesctl set performance
gsettings set org.gnome.desktop.session idle-delay 0
```

## 6. Check everything

Close all other programs, plug the laptop in, and do not use it meanwhile (about 6 min, longer when the simulation is slow; windows open and close by themselves):
```
cd ~/Repos/Autonomous-Aerial-Sensing-ME-4080-8243/module2/sim
./module2 check                    # ./module2 check --quick: only the installation, 10 s
```
It does what the students do in Meetings 1 to 4, only shorter: worlds, drone, PX4, QGroundControl, a flight, cameras, smoke, PM sensor,
recording, one mission with the class quad, stitching and overlay. It also checks that the NVIDIA card draws, and how fast the simulation
runs. The last lines must say **READY for Module 2, Meetings 1 to 4.** `LOOK` lines work, but read them; `FAILED` lines say what to do.
The report and the pictures it made are in `logs/check/`. The students' files are not changed.

If Gazebo crashes, stays black, or is not drawn by the NVIDIA card:
1. Is the session Xorg? `echo $XDG_SESSION_TYPE` must say `x11` (step 1.5).
2. Make the NVIDIA card draw everything: `sudo prime-select nvidia`, reboot, check again (`sudo prime-select on-demand` undoes it).
3. Keep `logs/check/` and a screenshot.

If the simulation is slow (below 80 % of real time): plugged in, power mode `performance`, other programs closed? Then make the Gazebo
window smaller, the camera pictures smaller (panel **Cameras**), or delete cameras that are not needed.

## 7. Try by hand what the check cannot test

1. Follow the Meeting 1 page up to the first flight, with the mouse: Model library, click a model, click in the scene, save the world.
2. QGroundControl: the drone's camera video at the lower left; Takeoff, click the map → Go to location, Return.
3. Smoke panel (`./module2 open_world smoke_plume`): move the flow direction slider, the smoke turns within about 30 s. **Reset** at the end.
4. The transmitter: calibration in QGroundControl, once per laptop (Meeting 1 page).
5. Close the lid, open it again: does the screen come back, and does `nvidia-smi` still work?
6. Leave `./module2 start_sim smoke_plume --panels` running for an hour: no freeze? Then `./module2 stop_all`.

## 8. Record the results

Send `logs/check/report.txt` to Srijan, with what you saw in step 7.

## 9. Install by hand (only if step 5 fails)

The same as `install_all.sh`, one part at a time.

System packages:
```
bash setup/install_system.sh
gz sim --versions          # expect 8.x
```
PX4:
```
mkdir -p ~/px4-module2 && cd ~/px4-module2
git clone --branch v1.16.2 --recursive --depth 1 --shallow-submodules https://github.com/PX4/PX4-Autopilot.git
cd PX4-Autopilot
bash Tools/setup/ubuntu.sh --no-nuttx
git -C platforms/nuttx/NuttX/nuttx tag nuttx-10.3.0
make px4_sitl_default
```
- The `tag` line prevents a known build error with this kind of download.
- The location `~/px4-module2/PX4-Autopilot` matters: `./module2` looks there.
- Build ends with `[100%]` or `ninja: no work to do`. If it stops with `Killed` (out of memory): close other programs and run
  `make px4_sitl_default` again (it continues).

Python tools, plugins and QGroundControl:
```
cd ~/Repos/Autonomous-Aerial-Sensing-ME-4080-8243/module2/sim
python3 -m venv --system-site-packages .venv
.venv/bin/pip install -r scripts/requirements.txt
bash setup/gazebo_messages_2204.sh       # only on Ubuntu 22.04
./module2 build
./module2 get_qgc
```
If the plugin build fails, `cmake --build build/plugins` shows the error. A missing package:
`sudo apt install libgz-sim8-dev libgz-gui8-dev qtbase5-dev qtdeclarative5-dev qtquickcontrols2-5-dev`.

## 10. Before leaving a shared laptop

Log out of your own accounts:
```
gh auth logout
claude          # then type /logout
```
The simulation can stay: this repository has no course material in it.
