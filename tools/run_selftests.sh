#!/usr/bin/env bash
#
# Runs every self-test the binary lists and reports the ones that fail, each with its log.
#
#   tools/run_selftests.sh <folder holding MikanTrack or MikanTrack.exe>
#
# The tests run from the binary's own folder, since the models and resources they read are
# found relative to it. The list comes from --list-tests, so a new test is picked up with
# no change here. Exits nonzero when a test fails or none is listed. Runs under Git Bash on
# Windows as it does on Linux, and under the bash 3.2 macOS has, which rules out mapfile and
# expanding an empty array.

set -uo pipefail

if [[ $# -ne 1 ]]; then
	echo "usage: $0 <folder holding the MikanTrack binary>" >&2
	exit 2
fi

cd "$1" || exit 2

if [[ -f ./MikanTrack.exe ]]; then
	BINARY=./MikanTrack.exe
elif [[ -f ./MikanTrack ]]; then
	BINARY=./MikanTrack
else
	echo "No MikanTrack binary in $1" >&2
	exit 2
fi

# The flags under the self-tests heading of the list, up to the next heading
TEST_FLAGS=()
while IFS= read -r flag; do
	TEST_FLAGS+=("${flag}")
done < <("${BINARY}" --list-tests | tr -d '\r' |
	awk '/^self-tests:/{inSelfTests=1; next} /^[a-z]/{inSelfTests=0} inSelfTests && $1 ~ /^--/{print $1}')

if [[ ${#TEST_FLAGS[@]} -eq 0 ]]; then
	echo "The binary listed no self-tests" >&2
	exit 1
fi

FAILED_FLAGS=()
for flag in "${TEST_FLAGS[@]}"; do
	if "${BINARY}" "${flag}" >/dev/null 2>&1; then
		echo "passed ${flag}"
	else
		echo "FAILED ${flag}"
		FAILED_FLAGS+=("${flag}")
	fi
done

# Each test writes <flag without its dashes>.log beside the binary
for flag in ${FAILED_FLAGS[@]+"${FAILED_FLAGS[@]}"}; do
	log_file="${flag#--}.log"
	echo "===== ${log_file} ====="
	if [[ -f "${log_file}" ]]; then
		cat "${log_file}"
	else
		echo "(no log was written)"
	fi
done

echo "${#TEST_FLAGS[@]} self-tests run, ${#FAILED_FLAGS[@]} failed"
[[ ${#FAILED_FLAGS[@]} -eq 0 ]]
