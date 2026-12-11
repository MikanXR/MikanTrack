#!/usr/bin/env bash
#
# macOS counterpart of InitialSetup_x64.bat and InitialSetup.sh: fetches the submodules, the
# dependencies the build reads out of deps/, and the models, avatars and test inputs.
#
#   ./InitialSetup_macOS.sh          fetch and build whatever is missing
#   ./InitialSetup_macOS.sh --brew   also install the build tools with Homebrew first
#   ./InitialSetup_macOS.sh --clean  remove deps/ first, so every dependency is fetched again
#   ./InitialSetup_macOS.sh --skip-submodules  leave thirdparty/ as it is, for a checkout
#                                    that has already fetched the submodules it wants
#
# Homebrew supplies tools only. Every library the build links is built or unpacked here for
# the deployment target below, since a Homebrew library is built for the host's macOS and
# names an absolute install path, so it cannot ship inside an app.
#
# Each dependency, model and file is skipped when it is already present, so a rerun after a
# failed step picks up where it stopped. Baseline: Apple silicon, Xcode's clang.

set -euo pipefail

# A dependency's folder under deps/ is what marks it done, so one that a failed step left
# half filled is removed on the way out
IN_PROGRESS_DIR=""
trap 'if [[ -n "${IN_PROGRESS_DIR}" ]]; then rm -rf "${IN_PROGRESS_DIR}"; fi' EXIT

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
DEPS_DIR="${ROOT_DIR}/deps"
MODELS_DIR="${ROOT_DIR}/models"
JOBS="$(sysctl -n hw.ncpu)"

# The oldest macOS the app and every library here runs on
export MACOSX_DEPLOYMENT_TARGET="14.0"
ARCH="arm64"

# SDL2, GLEW and OpenCV are the versions the other two setup scripts fetch or build. ONNX
# Runtime is newer than theirs: MikanCommon's CoreML provider needs options this release has.
SDL2_VERSION="2.30.10"
GLEW_VERSION="2.2.0"
OPENCV_VERSION="4.10.0"
ONNXRUNTIME_VERSION="1.32.0"
ONNXRUNTIME_SHA256="8ddca23f532b9d4fbb279ba9b08dab6c0ac94fdc9aec2eb44a1db7049216c043"

BREW_PACKAGES=(cmake ninja)

DO_BREW=0
DO_CLEAN=0
DO_SUBMODULES=1
for arg in "$@"; do
	case "${arg}" in
		--brew) DO_BREW=1 ;;
		--clean) DO_CLEAN=1 ;;
		--skip-submodules) DO_SUBMODULES=0 ;;
		*)
			echo "Unknown argument: ${arg}" >&2
			exit 2
			;;
	esac
done

if [[ "${DO_BREW}" -eq 1 ]]; then
	echo "Installing build tools..."
	brew install "${BREW_PACKAGES[@]}"
fi

if [[ "${DO_CLEAN}" -eq 1 ]]; then
	echo "Removing deps/..."
	rm -rf "${DEPS_DIR}"
fi

# download <url> <output file>
download()
{
	echo "Downloading $2..."
	curl --fail --location --retry 3 --output "$2" "$1"
}

# cmake_dependency <name> <source folder> <cmake arguments...>
# Configures, builds, and installs a CMake project into deps/<name>, with its libraries
# named by run path so an app finds the copies it ships. The policy floor lets a current
# CMake configure the projects here that declare a minimum it no longer supports.
cmake_dependency()
{
	local name="$1"
	local source_dir="$2"
	shift 2
	cmake -S "${source_dir}" -B "${name}-build" -G Ninja \
		-DCMAKE_BUILD_TYPE=Release \
		-DCMAKE_INSTALL_PREFIX="${DEPS_DIR}/${name}" \
		-DCMAKE_INSTALL_LIBDIR=lib \
		-DCMAKE_OSX_ARCHITECTURES="${ARCH}" \
		-DCMAKE_OSX_DEPLOYMENT_TARGET="${MACOSX_DEPLOYMENT_TARGET}" \
		-DCMAKE_INSTALL_NAME_DIR="@rpath" \
		-DCMAKE_POLICY_VERSION_MINIMUM=3.5 \
		"$@"
	cmake --build "${name}-build" --parallel "${JOBS}"
	# A failed install is removed, so that a rerun does not take it for finished
	cmake --install "${name}-build" || { rm -rf "${DEPS_DIR:?}/${name}"; exit 1; }
	rm -rf "${name}-build"
}

# The submodules under thirdparty/ (imgui, implot, ImGuizmo, glm, nlohmann_json,
# readerwriterqueue, cgltf, tracy). The container tooling under tools/ is for the Linux
# release alone. A copy of the tree without git has them already.
if [[ "${DO_SUBMODULES}" -eq 1 && -d "${ROOT_DIR}/.git" ]]; then
	echo "Updating git submodules..."
	git -C "${ROOT_DIR}" submodule update --init --recursive thirdparty
fi

mkdir -p "${DEPS_DIR}"
cd "${DEPS_DIR}"

# SDL2, built from source as a dynamic library
if [[ ! -d sdl2 ]]; then
	download "https://github.com/libsdl-org/SDL/releases/download/release-${SDL2_VERSION}/SDL2-${SDL2_VERSION}.tar.gz" sdl2.tar.gz
	rm -rf sdl2-src sdl2-build
	mkdir -p sdl2-src
	tar -xzf sdl2.tar.gz -C sdl2-src --strip-components=1
	rm sdl2.tar.gz
	cmake_dependency sdl2 sdl2-src -DSDL_SHARED=ON -DSDL_STATIC=OFF -DSDL_TEST=OFF
	rm -rf sdl2-src
fi

# GLEW, built from source as a dynamic library, from the release archive, which carries the
# generated sources the repository does not
if [[ ! -d glew ]]; then
	download "https://github.com/nigels-com/glew/releases/download/glew-${GLEW_VERSION}/glew-${GLEW_VERSION}.tgz" glew.tgz
	rm -rf glew-src glew-build
	mkdir -p glew-src
	tar -xzf glew.tgz -C glew-src --strip-components=1
	rm glew.tgz
	cmake_dependency glew glew-src/build/cmake -DBUILD_UTILS=OFF
	cp glew-src/LICENSE.txt glew/LICENSE.txt
	rm -rf glew-src
fi

# OpenCV, built from source as shared libraries with the module list InitialSetup.sh builds.
# imgcodecs reads and writes PNG and JPEG through the copies OpenCV carries, so it links
# none the machine has. The capture backends, the GUI toolkits and the other image formats
# are named off for the same reason.
if [[ ! -d opencv ]]; then
	download "https://github.com/opencv/opencv/archive/refs/tags/${OPENCV_VERSION}.tar.gz" opencv.tar.gz
	rm -rf opencv-src opencv-build
	mkdir -p opencv-src
	tar -xzf opencv.tar.gz -C opencv-src --strip-components=1
	rm opencv.tar.gz
	cmake_dependency opencv opencv-src \
		-DBUILD_LIST=core,imgproc,imgcodecs,calib3d,features2d,flann,objdetect \
		-DBUILD_SHARED_LIBS=ON \
		-DBUILD_TESTS=OFF -DBUILD_PERF_TESTS=OFF -DBUILD_EXAMPLES=OFF -DBUILD_opencv_apps=OFF \
		-DBUILD_JAVA=OFF -DBUILD_opencv_python3=OFF -DBUILD_opencv_python2=OFF \
		-DWITH_PNG=ON -DWITH_JPEG=ON -DBUILD_ZLIB=ON -DBUILD_PNG=ON -DBUILD_JPEG=ON \
		-DWITH_FFMPEG=OFF -DWITH_GSTREAMER=OFF -DWITH_QT=OFF -DWITH_AVFOUNDATION=OFF \
		-DWITH_OPENCL=OFF -DWITH_IPP=OFF -DWITH_CUDA=OFF -DWITH_ITT=OFF \
		-DWITH_1394=OFF -DWITH_OPENEXR=OFF -DWITH_TIFF=OFF -DWITH_WEBP=OFF -DWITH_OPENJPEG=OFF \
		-DWITH_JASPER=OFF -DWITH_EIGEN=OFF
	rm -rf opencv-src
fi

# OpenCV's own license text, which its install leaves out and a package that bundles the
# libraries carries beside the third-party texts the install does write
OPENCV_LICENSE="opencv/share/licenses/opencv4/LICENSE"
if [[ ! -f "${OPENCV_LICENSE}" ]]; then
	mkdir -p "$(dirname "${OPENCV_LICENSE}")"
	download "https://raw.githubusercontent.com/opencv/opencv/${OPENCV_VERSION}/LICENSE" "${OPENCV_LICENSE}"
fi

# ONNX Runtime, the release archive for Apple silicon, which carries the CoreML provider
if [[ ! -d onnxruntime ]]; then
	download "https://github.com/microsoft/onnxruntime/releases/download/v${ONNXRUNTIME_VERSION}/onnxruntime-osx-arm64-${ONNXRUNTIME_VERSION}.tgz" onnxruntime.tgz
	echo "${ONNXRUNTIME_SHA256}  onnxruntime.tgz" | shasum -a 256 --check
	IN_PROGRESS_DIR="${DEPS_DIR}/onnxruntime"
	mkdir -p onnxruntime
	tar -xzf onnxruntime.tgz -C onnxruntime --strip-components=1
	rm onnxruntime.tgz
	IN_PROGRESS_DIR=""
fi

# ---------------------------------------------------------------- ML models
# MediaPipe models converted to ONNX, hosted by the OpenCV Zoo project (Apache-2.0)
mkdir -p "${MODELS_DIR}/avatars"
cd "${MODELS_DIR}"

if [[ ! -f palm_detection.onnx ]]; then
	download "https://huggingface.co/opencv/opencv_zoo/resolve/main/models/palm_detection_mediapipe/palm_detection_mediapipe_2023feb.onnx" palm_detection.onnx
fi
if [[ ! -f hand_landmark.onnx ]]; then
	download "https://huggingface.co/opencv/opencv_zoo/resolve/main/models/handpose_estimation_mediapipe/handpose_estimation_mediapipe_2023feb.onnx" hand_landmark.onnx
fi
if [[ ! -f person_detection.onnx ]]; then
	download "https://huggingface.co/opencv/opencv_zoo/resolve/main/models/person_detection_mediapipe/person_detection_mediapipe_2023mar.onnx" person_detection.onnx
fi

# OpenMMLab RTMPose-m (body7), the top-down body backend (Apache-2.0), shipped as an
# MMDeploy SDK bundle of which only end2end.onnx is used
if [[ ! -f rtmpose_body.onnx ]]; then
	download "https://download.openmmlab.com/mmpose/v1/projects/rtmposev1/onnx_sdk/rtmpose-m_simcc-body7_pt-body7_420e-256x192-e48f03d0_20230504.zip" rtmpose_body.zip
	rm -rf rtmpose_tmp
	unzip -q -j rtmpose_body.zip '*/end2end.onnx' -d rtmpose_tmp
	mv rtmpose_tmp/end2end.onnx rtmpose_body.onnx
	rm -rf rtmpose_tmp rtmpose_body.zip
fi

# OpenMMLab RTMW3D-X (cocktail14, 384x288), the single-camera direct mode's backend
# (Apache-2.0), the torch ONNX export published on Hugging Face. 369 MB.
if [[ ! -f rtmw3d_wholebody.onnx ]]; then
	download "https://huggingface.co/Soykaf/RTMW3D-x/resolve/main/onnx/rtmw3d-x_8xb64_cocktail14-384x288-b0a0eab7_20240626.onnx?download=true" rtmw3d_wholebody.onnx
fi

# CC0 VRoid Studio sample avatars from the vrm-samples collection, read by
# --test-vrm-samples and loadable from the Avatar panel
if [[ ! -f avatars/fem_vroid.vrm ]]; then
	download "https://raw.githubusercontent.com/madjin/vrm-samples/master/vroid/fem_vroid.vrm" avatars/fem_vroid.vrm
fi
if [[ ! -f avatars/masc_vroid.vrm ]]; then
	download "https://raw.githubusercontent.com/madjin/vrm-samples/master/vroid/masc_vroid.vrm" avatars/masc_vroid.vrm
fi

cd "${ROOT_DIR}"

# One English and one Japanese speech clip, the inputs --viseme-bench measures the mouth
# backend on, published as assets of the bench-audio-1 release of this repository. A failed
# fetch is a warning, not a setup failure: the bench reports a missing clip itself.
BENCH_DIR="${ROOT_DIR}/resources/audio/bench"
mkdir -p "${BENCH_DIR}"
for clip in bench_en.wav bench_ja.wav; do
	if [[ ! -f "${BENCH_DIR}/${clip}" ]]; then
		download "https://github.com/MikanXR/MikanTrack/releases/download/bench-audio-1/${clip}" "${BENCH_DIR}/${clip}" \
			|| echo "Warning: ${clip} not fetched (release bench-audio-1 missing?)"
	fi
done

# The reference photo the --test-posemodel numeric cross-check scores its RTMPose decode against
if [[ ! -f rtm_demo.jpg ]]; then
	download "https://raw.githubusercontent.com/open-mmlab/mmdeploy/main/demo/resources/human-pose.jpg" rtm_demo.jpg
fi

echo "Initial setup complete. Dependencies are in ${DEPS_DIR}, models in ${MODELS_DIR}"
