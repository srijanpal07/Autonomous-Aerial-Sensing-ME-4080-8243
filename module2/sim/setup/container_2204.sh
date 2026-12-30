#!/usr/bin/env bash
# Ubuntu 22.04 only: make the container module2sim, a small Ubuntu 24.04 inside this computer.
# install_all.sh runs this and then installs Gazebo, PX4 and the rest in the container. Asks for your password.
#
# On the computer itself only Podman (runs containers), distrobox (makes them easy to use, in ~/.local) and
# Terminator are installed. An older Gazebo or ROS 2 stays as it is. ./module2 goes into the container by itself.
# The container sees your files, screen, graphics card and transmitter. Its own home folder: ~/module2-home
# Remove it:  ~/.local/bin/distrobox rm module2sim     then delete ~/module2-home
set -euo pipefail

NAME=${MODULE2_CONTAINER:-module2sim}
BOX="$HOME/.local/bin/distrobox"
BOX_VERSION=1.8.2.5                                  # the tested one

if lspci | grep -qi 'vga.*nvidia\|3d.*nvidia' && ! nvidia-smi >/dev/null 2>&1; then
  echo "The NVIDIA card has no working driver yet. First LAPTOP_SETUP.md, step 2, then run this again."; exit 1
fi

echo "== Podman and Terminator"
missing=()
for p in podman uidmap git terminator; do dpkg -s $p >/dev/null 2>&1 || missing+=($p); done
[ ${#missing[@]} = 0 ] || { sudo apt-get update; sudo apt-get install -y "${missing[@]}"; }

echo "== distrobox"
if [ ! -x "$BOX" ]; then
  src=$(mktemp -d)
  git -c advice.detachedHead=false clone -q --depth 1 --branch $BOX_VERSION https://github.com/89luca89/distrobox.git "$src"
  (cd "$src" && ./install --prefix "$HOME/.local" >/dev/null)
  rm -rf "$src"
fi

echo "== Container $NAME (Ubuntu 24.04)"
if podman container exists "$NAME"; then
  echo "Already there."
else
  nvidia=(); nvidia-smi >/dev/null 2>&1 && nvidia=(--nvidia)
  # A log file of its own: the container prints thousands of lines when it starts. Ubuntu's journal drops some of
  # them, and when "done" is among them, distrobox waits for it forever (first course laptop, Dec 29).
  "$BOX" create --yes --name "$NAME" --image docker.io/library/ubuntu:24.04 "${nvidia[@]}" \
    --additional-flags "--log-driver k8s-file" --home "${MODULE2_CONTAINER_HOME:-$HOME/module2-home}"
fi
"$BOX" enter "$NAME" -- sh -c '[ -e ~/Repos ] || ln -s "$1/Repos" ~/Repos' - "$HOME"      # ~/Repos also works inside
