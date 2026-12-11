#!/usr/bin/env bash
#
# Configures the Ninja build tree in build/, the macOS counterpart of
# GenerateProjectFiles_X64.bat. Run InitialSetup_macOS.sh first. The binary and the files
# it runs with land in build/bin.
#
# The build is for arm64 with a deployment target of macOS 14, the target the libraries in
# deps/ were built for.
#
# The build type is RelWithDebInfo unless CMAKE_BUILD_TYPE names another, and extra
# arguments are passed to cmake, e.g. -DCMAKE_BUILD_TYPE=Release.
#
# The tree carries the Tracy profiler client. Pass -DMIKANTRACK_TRACY=OFF to leave it out,
# which a release build does.
#
# The build tree is <repo>/build unless MIKAN_BUILD_TREE names another folder under the repo.
#
# MIKAN_COMMON_DIR builds against a local MikanCommon checkout in place of the pinned commit.
# The build tree remembers it, so clear it with cmake -UFETCHCONTENT_SOURCE_DIR_MIKANCOMMON.

set -euo pipefail

REPO_ROOT_PATH="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BUILD_ROOT_PATH="${REPO_ROOT_PATH}/${MIKAN_BUILD_TREE:-build}"

MIKAN_COMMON_OVERRIDE=()
if [[ -n "${MIKAN_COMMON_DIR:-}" ]]; then
	MIKAN_COMMON_OVERRIDE=("-DFETCHCONTENT_SOURCE_DIR_MIKANCOMMON=${MIKAN_COMMON_DIR}")
fi

# The system's bash is 3.2, where expanding an empty array under set -u is an error, so the
# override expands only when it is set. Frameworks are searched last, so a library in deps/
# is found before a framework of the same name.
cmake -S "${REPO_ROOT_PATH}" -B "${BUILD_ROOT_PATH}" -G Ninja \
	-DCMAKE_BUILD_TYPE="${CMAKE_BUILD_TYPE:-RelWithDebInfo}" \
	-DCMAKE_OSX_DEPLOYMENT_TARGET=14.0 \
	-DCMAKE_OSX_ARCHITECTURES=arm64 \
	-DCMAKE_FIND_FRAMEWORK=LAST \
	-DMIKANTRACK_TRACY=ON \
	${MIKAN_COMMON_OVERRIDE[@]+"${MIKAN_COMMON_OVERRIDE[@]}"} \
	"$@"

echo "Configured ${BUILD_ROOT_PATH}. Build with: cmake --build ${BUILD_ROOT_PATH} --parallel"
