#!/usr/bin/env bash
#
# Runs self-tests of an unpacked release through its launcher, from another working
# directory, and prints each test's log. A test that exits nonzero fails the run.
#
#   tools/linux/smoke_test.sh <folder the tarball was unpacked into> <--test-flag>...
#
# Run from another directory so that a launcher which does not make its own folder the
# working directory fails here.

set -uo pipefail

if [[ $# -lt 2 ]]; then
	echo "usage: $0 <unpacked folder> <--test-flag>..." >&2
	exit 2
fi

FOLDER="$(cd "$1" && pwd)" || exit 2
shift

test -x "${FOLDER}/MikanTrack" || { echo "MikanTrack is not at the folder root"; exit 1; }
test -x "${FOLDER}/mikantrack.sh" || { echo "mikantrack.sh is not at the folder root"; exit 1; }

cd /tmp || exit 2
for flag in "$@"; do
	"${FOLDER}/mikantrack.sh" "${flag}"
	code=$?
	log="${FOLDER}/${flag#--}.log"
	echo "===== ${flag#--}.log ====="
	if [[ -f "${log}" ]]; then
		cat "${log}"
	fi
	if [[ "${code}" -ne 0 ]]; then
		echo "${flag} failed with exit code ${code}"
		exit 1
	fi
done
