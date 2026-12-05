#!/bin/sh
# The additions the build needs over the steamrt4 SDK image, run once as root inside it
# while tools/steamrt/run.sh builds the image. Every package here is a build-time need.
# What the release needs at run time and the Platform runtime lacks is bundled by
# tools/package.py, not installed here.

set -eu

export DEBIAN_FRONTEND=noninteractive

# The development packages InitialSetup.sh names for Ubuntu, under their Debian 13 names,
# less what the SDK image already carries
apt-get update
apt-get install -y --no-install-recommends \
	pkg-config \
	libglew-dev libgl-dev libjpeg-dev libssl-dev \
	libx11-dev libxext-dev libxcursor-dev libxi-dev libxfixes-dev libxrandr-dev libxss-dev \
	libxkbcommon-dev libwayland-dev wayland-protocols libdecor-0-dev libdrm-dev libgbm-dev libegl-dev \
	libasound2-dev libpulse-dev libudev-dev libdbus-1-dev
rm -rf /var/lib/apt/lists/*
