#!/usr/bin/env bash
# Module 2 simulation – system packages (needs sudo).
# Works on Ubuntu 22.04 and 24.04.
# Installs: Gazebo Harmonic, GStreamer (camera video to QGroundControl), Python venv support, Terminator, gedit.
# Safe to run more than once. Called by install_all.sh.
set -euo pipefail

codename=$(. /etc/os-release && echo "$VERSION_CODENAME")
case "$codename" in
  jammy|noble) ;;
  *) echo "Unsupported Ubuntu release: $codename (need 22.04 jammy or 24.04 noble)"; exit 1 ;;
esac

echo "== Base tools"
sudo apt-get update
# mesa-utils = glxinfo (which graphics card draws), used by ./module2 check
sudo apt-get install -y curl wget lsb-release gnupg git python3-venv python3-pip \
  build-essential cmake ninja-build pciutils mesa-utils xdg-utils

echo "== Terminator (terminal window that can be split: Ctrl+Shift+O, Ctrl+Shift+E)"
sudo apt-get install -y terminator

echo "== gedit (text editor, Meeting 4)"
sudo apt-get install -y gedit

echo "== Gazebo Harmonic (OSRF package repository)"
if [ ! -f /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg ]; then
  sudo curl -fsSL https://packages.osrfoundation.org/gazebo.gpg \
    -o /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg
fi
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] http://packages.osrfoundation.org/gazebo/ubuntu-stable $codename main" \
  | sudo tee /etc/apt/sources.list.d/gazebo-stable.list > /dev/null
sudo apt-get update
# An older Gazebo (for example with ROS 2 Humble on 22.04) cannot stay next to this one: ask before it is removed.
removed=$(apt-get install -s gz-harmonic | awk '/^Remv/ {print $2}' | paste -sd' ')
if [ -n "$removed" ]; then
  echo "Gazebo Harmonic replaces these installed packages: $removed"
  read -rp "Remove them and go on? [y/N] " answer < /dev/tty
  [[ $answer == [yY]* ]] || { echo "Stopped. Nothing was removed."; exit 1; }
fi
# gz-harmonic = simulator + GUI + dev headers (PX4 builds its Gazebo plugins against these).
# python3-gz-* = Python bindings used by the capture tool.
sudo apt-get install -y gz-harmonic python3-gz-transport13 python3-gz-msgs10

echo "== GStreamer (camera stream to QGroundControl)"
sudo apt-get install -y \
  gstreamer1.0-tools gstreamer1.0-plugins-base gstreamer1.0-plugins-good \
  gstreamer1.0-plugins-bad gstreamer1.0-plugins-ugly gstreamer1.0-libav \
  libgstreamer1.0-dev libgstreamer-plugins-base1.0-dev \
  python3-gi gir1.2-gstreamer-1.0 gir1.2-gst-plugins-base-1.0

echo "== QGroundControl runtime needs"
fuse_pkg=libfuse2; [ "$codename" = noble ] && fuse_pkg=libfuse2t64
sudo apt-get install -y "$fuse_pkg" libxcb-xinerama0 libxkbcommon-x11-0 libxcb-cursor0
# QGC needs serial-port access (for a USB transmitter / radio later).
sudo usermod -aG dialout "$USER" || true

echo
echo "Done. Check:  gz sim --versions   (expect 8.x)"
