#!/bin/sh
# Starts MikanTrack from the folder this script sits in, wherever it was unpacked. The
# models and resources are found relative to the working directory, so the folder becomes
# the working directory first. Arguments pass through.
cd "$(dirname "$(readlink -f "$0")")" || exit 1
exec ./MikanTrack "$@"
