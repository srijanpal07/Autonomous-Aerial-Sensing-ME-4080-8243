#!/usr/bin/env bash
# Module 2 simulation – install everything on a course laptop (Ubuntu 22.04 or 24.04), after LAPTOP_SETUP.md steps 1 to 3.
#
#     bash setup/install_all.sh
#
# On 24.04 everything is installed directly. On 22.04 it goes into a container with Ubuntu 24.04 (container_2204.sh),
# and ./module2 goes in there by itself; --direct installs on 22.04 itself instead.
# 20 min to 1 h, mostly downloads and the PX4 build. Asks for your password at the start.
# Did it stop halfway? Run it again: finished parts are skipped or done in seconds.
# Everything it prints is also in logs/install.log. Afterwards:  ./module2 check
set -euo pipefail

SIM="$(cd "$(dirname "$0")/.." && pwd)"
PX4="$HOME/px4-module2/PX4-Autopilot"               # ./module2 looks there
PX4_VERSION=v1.16.2

[ "$(id -u)" != 0 ] || { echo "Run it as yourself, without sudo."; exit 1; }
# Only Ubuntu's own programs: a Python from conda, for example, would not find Gazebo.
export PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin; unset PYTHONPATH LD_LIBRARY_PATH
release=$(. /etc/os-release && echo "$VERSION_ID")
box=${MODULE2_CONTAINER:-module2sim}
if [ ! -e /run/.containerenv ]; then
  if [ "$release" = 22.04 ] && [ "${1:-}" != --direct ]; then
    echo "Ubuntu 22.04: Module 2 is installed in a container with Ubuntu 24.04."
    bash "$SIM/setup/container_2204.sh"
    cd "$SIM"; exec "$HOME/.local/bin/distrobox" enter "$box" -- bash "$SIM/setup/install_all.sh"
  elif command -v podman >/dev/null && podman container exists "$box"; then
    echo "The container $box is still there, and ./module2 would use it. If you do not need it any more, remove it, then run this again:"
    echo "  ~/.local/bin/distrobox rm $box"; exit 1
  fi
fi
mkdir -p "$SIM/logs"
exec > >(tee "$SIM/logs/install.log") 2>&1
step="start"
trap 'echo; echo "STOPPED at: $step. The reason is in the lines above. Run the same command again to continue."' ERR
say() { step="$1"; echo; echo "######## $1"; }

free=$(df --output=avail -BG "$HOME" | tail -1 | tr -dc 0-9)
[ -d "$PX4/build" ] || [ "$free" -ge 25 ] || { echo "Only $free GB free on the disk; 25 GB are needed."; exit 1; }
sudo -v
# Keep the password valid: the downloads and builds take longer than sudo remembers it.
( while kill -0 $$ 2>/dev/null; do sudo -n true; sleep 50; done ) 2>/dev/null &

# Another Ubuntu than the last time (upgrade, or now in the container)? What was compiled for the old one must be made again.
changed() { [ -f "$1" ] && [ "$(cat "$1")" != "$release" ] && echo "Ubuntu changed from $(cat "$1") to $release: $2 again."; }
if changed "$SIM/build/.ubuntu_release" "the plugins and the Python tools are made"; then
  rm -rf "$SIM/.venv" "$SIM/build"
fi
if changed "$HOME/px4-module2/.ubuntu_release" "PX4 is built"; then
  find "$PX4/build/px4_sitl_default" -mindepth 1 -maxdepth 1 ! -name rootfs -exec rm -rf {} + 2>/dev/null || true   # rootfs: flight logs
fi
mkdir -p "$SIM/build" "$HOME/px4-module2"
echo "$release" | tee "$SIM/build/.ubuntu_release" > "$HOME/px4-module2/.ubuntu_release"

say "1/6 System packages: Gazebo, video, Terminator"
bash "$SIM/setup/install_system.sh"

say "2/6 PX4: download"
if [ -f "$PX4/.module2_downloaded" ]; then
  echo "Already there."
else
  rm -rf "$PX4"                                      # a download that stopped halfway cannot be continued
  mkdir -p "$(dirname "$PX4")"
  git clone --branch $PX4_VERSION --recursive --depth 1 --shallow-submodules \
    https://github.com/PX4/PX4-Autopilot.git "$PX4"
  touch "$PX4/.module2_downloaded"
fi

say "3/6 PX4: its own packages, then build (the longest part)"
cd "$PX4"
bash Tools/setup/ubuntu.sh --no-nuttx
# This kind of download has no NuttX version number, and the build asks for one.
git -C platforms/nuttx/NuttX/nuttx tag nuttx-10.3.0 2>/dev/null || true
make px4_sitl_default || make -j4 px4_sitl_default   # again with less memory

say "4/6 Python tools"
cd "$SIM"
python3 -m venv --system-site-packages .venv
.venv/bin/pip install -r scripts/requirements.txt
[ "$release" != 22.04 ] || bash setup/gazebo_messages_2204.sh

say "5/6 Our Gazebo plugins and the class quad"
./module2 build
[ -f drones/class_quad.json ] || ./module2 build_drone

say "6/6 QGroundControl"
./module2 get_qgc 2>&1 | { grep -vE '^ *[0-9]+K [ .]' || true; }        # without wget's thousands of progress lines

echo
echo "Everything is installed."
if lspci 2>/dev/null | grep -qi 'vga.*nvidia\|3d.*nvidia' && ! nvidia-smi >/dev/null 2>&1; then
  echo "But the NVIDIA card has no working driver yet: LAPTOP_SETUP.md, step 2."
fi
echo "Next: restart the laptop, then run  ./module2 check"
