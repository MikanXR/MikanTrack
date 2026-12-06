#!/usr/bin/env bash
#
# Linux counterpart of InitialSetup_x64.bat: fetches the submodules, the dependencies the
# build reads out of deps/, and the models, avatars and test inputs.
#
#   ./InitialSetup.sh          fetch and build whatever is missing
#   ./InitialSetup.sh --apt    also install the distro packages first (uses sudo)
#   ./InitialSetup.sh --cuda   take the GPU package of ONNX Runtime and the NVIDIA libraries its
#                              CUDA provider loads, about 2 GB of downloads and 2.6 GB on disk,
#                              for inference on an NVIDIA GPU. Without it inference runs on the CPU.
#   ./InitialSetup.sh --clean  remove deps/ first, so every dependency is fetched again
#   ./InitialSetup.sh --skip-submodules  leave thirdparty/ as it is, for a checkout that
#                              has already fetched the submodules it wants
#
# Unlike the Windows script, a plain run never deletes deps/. Each dependency, model and
# file is skipped when it is already present, so a rerun after a failed step picks up where
# it stopped. Baseline: Ubuntu 24.04 with its system GCC.

set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
DEPS_DIR="${ROOT_DIR}/deps"
MODELS_DIR="${ROOT_DIR}/models"
JOBS="$(nproc)"

SDL2_VERSION="2.30.10"
OPENCV_VERSION="4.10.0"
ONNXRUNTIME_VERSION="1.20.1"
# The CUDA and cuDNN releases the ONNX Runtime GPU package above was built against, CUDA 12 and
# cuDNN 9, are pinned in MikanCommon, in the list its fetch script reads.
MIKANCOMMON_RAW_URL="https://raw.githubusercontent.com/MikanXR/MikanCommon"

# The packages the build links against or needs to run its tools. GLEW, OpenGL, libjpeg
# and libcrypto are taken from the system. The third group is the display, input and sound
# headers the SDL2 build below compiles its backends against: a backend whose headers are
# missing is left out of the library without an error. zenity is what the file dialogs open.
APT_PACKAGES=(
	build-essential cmake ninja-build pkg-config git curl unzip
	libglew-dev libgl-dev libjpeg-dev libssl-dev
	libx11-dev libxext-dev libxcursor-dev libxi-dev libxfixes-dev libxrandr-dev libxss-dev
	libxkbcommon-dev libwayland-dev wayland-protocols libdecor-0-dev libdrm-dev libgbm-dev libegl-dev
	libasound2-dev libpulse-dev libudev-dev libdbus-1-dev
	zenity
)

DO_APT=0
DO_CLEAN=0
DO_CUDA=0
DO_SUBMODULES=1
for arg in "$@"; do
	case "${arg}" in
		--apt) DO_APT=1 ;;
		--clean) DO_CLEAN=1 ;;
		--cuda) DO_CUDA=1 ;;
		--skip-submodules) DO_SUBMODULES=0 ;;
		*)
			echo "Unknown argument: ${arg}" >&2
			exit 2
			;;
	esac
done

if [[ "${DO_APT}" -eq 1 ]]; then
	echo "Installing distro packages..."
	sudo apt-get -o Acquire::Retries=5 update
	sudo apt-get -o Acquire::Retries=5 install -y "${APT_PACKAGES[@]}"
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

# The submodules under thirdparty/ (imgui, implot, ImGuizmo, glm, nlohmann_json,
# readerwriterqueue, cgltf, tracy). A copy of the tree without git has them already.
if [[ "${DO_SUBMODULES}" -eq 1 && -d "${ROOT_DIR}/.git" ]]; then
	echo "Updating git submodules..."
	git -C "${ROOT_DIR}" submodule update --init --recursive
fi

mkdir -p "${DEPS_DIR}"
cd "${DEPS_DIR}"

# SDL2, built from source at the version the Windows build takes prebuilt. A distro's
# libSDL2 may be the sdl2-compat layer over SDL3, which a release cannot bundle: it loads
# the SDL3 of the machine it runs on, and one built for a newer distro does not load on an
# older one. This build loads the display and sound libraries at run time by name, so the
# library itself links nothing past glibc. Its PipeWire backend is off, since this version
# does not compile against the PipeWire headers of a current distro: sound reaches
# PipeWire through the PulseAudio server it runs.
if [[ ! -d sdl2 ]]; then
	download "https://github.com/libsdl-org/SDL/releases/download/release-${SDL2_VERSION}/SDL2-${SDL2_VERSION}.tar.gz" sdl2.tar.gz
	rm -rf sdl2-src sdl2-build
	mkdir -p sdl2-src
	tar -xzf sdl2.tar.gz -C sdl2-src --strip-components=1
	rm sdl2.tar.gz
	cmake -S sdl2-src -B sdl2-build -G Ninja \
		-DCMAKE_BUILD_TYPE=Release \
		-DCMAKE_INSTALL_PREFIX="${DEPS_DIR}/sdl2" \
		-DCMAKE_INSTALL_LIBDIR=lib \
		-DSDL_SHARED=ON -DSDL_STATIC=OFF -DSDL_TEST=OFF -DSDL_PIPEWIRE=OFF
	cmake --build sdl2-build --parallel "${JOBS}"
	# A failed install is removed, so that a rerun does not take it for finished
	cmake --install sdl2-build || { rm -rf "${DEPS_DIR}/sdl2"; exit 1; }
	rm -rf sdl2-src sdl2-build
fi

# OpenCV, built from source as shared libraries: the code needs 4.7 or later for objdetect's
# ArUco detector, and Ubuntu 24.04 packages 4.6. BUILD_LIST names the modules the app
# includes, plus the two calib3d depends on. imgcodecs reads and writes PNG and JPEG. The
# capture backends, the GUI toolkits and the other image formats are named off, since
# OpenCV otherwise links whichever of their libraries the machine happens to have.
if [[ ! -d opencv ]]; then
	download "https://github.com/opencv/opencv/archive/refs/tags/${OPENCV_VERSION}.tar.gz" opencv.tar.gz
	rm -rf opencv-src opencv-build
	mkdir -p opencv-src
	tar -xzf opencv.tar.gz -C opencv-src --strip-components=1
	rm opencv.tar.gz
	cmake -S opencv-src -B opencv-build -G Ninja \
		-DCMAKE_BUILD_TYPE=Release \
		-DCMAKE_INSTALL_PREFIX="${DEPS_DIR}/opencv" \
		-DBUILD_LIST=core,imgproc,imgcodecs,calib3d,features2d,flann,objdetect \
		-DBUILD_SHARED_LIBS=ON \
		-DBUILD_TESTS=OFF -DBUILD_PERF_TESTS=OFF -DBUILD_EXAMPLES=OFF -DBUILD_opencv_apps=OFF \
		-DBUILD_JAVA=OFF -DBUILD_opencv_python3=OFF -DBUILD_opencv_python2=OFF \
		-DWITH_PNG=ON -DWITH_JPEG=ON \
		-DWITH_FFMPEG=OFF -DWITH_GSTREAMER=OFF -DWITH_GTK=OFF -DWITH_QT=OFF -DWITH_V4L=OFF \
		-DWITH_OPENCL=OFF -DWITH_IPP=OFF -DWITH_CUDA=OFF -DWITH_ITT=OFF \
		-DWITH_1394=OFF -DWITH_OPENEXR=OFF -DWITH_TIFF=OFF -DWITH_WEBP=OFF -DWITH_OPENJPEG=OFF \
		-DWITH_JASPER=OFF
	cmake --build opencv-build --parallel "${JOBS}"
	# A failed install is removed, so that a rerun does not take it for finished
	cmake --install opencv-build || { rm -rf "${DEPS_DIR}/opencv"; exit 1; }
	rm -rf opencv-src opencv-build
fi

# OpenCV's own license text, which its install leaves out and a package that bundles the
# libraries carries beside the third-party texts the install does write
OPENCV_LICENSE="opencv/share/licenses/opencv4/LICENSE"
if [[ ! -f "${OPENCV_LICENSE}" ]]; then
	mkdir -p "$(dirname "${OPENCV_LICENSE}")"
	download "https://raw.githubusercontent.com/opencv/opencv/${OPENCV_VERSION}/LICENSE" "${OPENCV_LICENSE}"
fi

# ONNX Runtime, from the same NuGet feed the Windows script uses. A .nupkg is a zip holding the
# headers and a native library per platform. Only the headers, the Linux libraries and the license
# texts are kept, in the layout the Windows package has. Without --cuda it is the CPU package. With
# it, it is the GPU package, which is the CPU package plus the CUDA provider library, and a CPU
# folder from an earlier run is replaced. A run without --cuda keeps a GPU folder as it is.
ONNXRUNTIME_LIB_DIR="onnxruntime/runtimes/linux-x64/native"
if [[ "${DO_CUDA}" -eq 1 ]]; then
	if [[ ! -f "${ONNXRUNTIME_LIB_DIR}/libonnxruntime_providers_cuda.so" ]]; then
		rm -rf onnxruntime
		download "https://api.nuget.org/v3-flatcontainer/microsoft.ml.onnxruntime.gpu.linux/${ONNXRUNTIME_VERSION}/microsoft.ml.onnxruntime.gpu.linux.${ONNXRUNTIME_VERSION}.nupkg" onnxruntime.nupkg
		unzip -q onnxruntime.nupkg 'buildTransitive/native/include/*' 'runtimes/linux-x64/native/*' LICENSE ThirdPartyNotices.txt -d onnxruntime
		rm onnxruntime.nupkg
		# This package keeps its headers one folder over from where the CPU package does
		mkdir -p onnxruntime/build/native
		mv onnxruntime/buildTransitive/native/include onnxruntime/build/native/include
		rm -rf onnxruntime/buildTransitive
		# The TensorRT provider is not used
		rm "${ONNXRUNTIME_LIB_DIR}/libonnxruntime_providers_tensorrt.so"
		# The package names the library by its bare name, and the loader asks for its soname
		ln -s libonnxruntime.so "${ONNXRUNTIME_LIB_DIR}/libonnxruntime.so.1"
	fi
elif [[ ! -f "${ONNXRUNTIME_LIB_DIR}/libonnxruntime.so" ]]; then
	rm -rf onnxruntime
	download "https://api.nuget.org/v3-flatcontainer/microsoft.ml.onnxruntime/${ONNXRUNTIME_VERSION}/microsoft.ml.onnxruntime.${ONNXRUNTIME_VERSION}.nupkg" onnxruntime.nupkg
	unzip -q onnxruntime.nupkg 'build/native/include/*' 'runtimes/linux-x64/native/*' LICENSE ThirdPartyNotices.txt -d onnxruntime
	rm onnxruntime.nupkg
	# The package names the library by its bare name, and the loader asks for its soname
	ln -s libonnxruntime.so "${ONNXRUNTIME_LIB_DIR}/libonnxruntime.so.1"
fi

# The NVIDIA libraries the CUDA provider loads, beside the provider library, which is where a
# run from the build tree looks for them. MikanCommon holds the list of the archives they come
# from and the script that fetches them. Both are read at the commit CMakeLists.txt pins, so the
# libraries are the ones the preload the build compiles asks for, and a release ships the same
# two files. The provider library is here already, from the GPU package above, so the list's
# line for that package is left out.
if [[ "${DO_CUDA}" -eq 1 ]]; then
	MIKANCOMMON_COMMIT="$(sed -n '/GIT_REPOSITORY.*MikanXR\/MikanCommon/{n;s/.*"\([0-9a-f]\{40\}\)".*/\1/p}' "${ROOT_DIR}/CMakeLists.txt")"
	if [[ -z "${MIKANCOMMON_COMMIT}" ]]; then
		echo "No MikanCommon commit is pinned in CMakeLists.txt" >&2
		exit 1
	fi
	if [[ "$(cat nvidia-runtime/COMMIT 2> /dev/null)" != "${MIKANCOMMON_COMMIT}" ]]; then
		rm -rf nvidia-runtime
		mkdir nvidia-runtime
		for file in fetch-nvidia.sh runtime.txt; do
			download "${MIKANCOMMON_RAW_URL}/${MIKANCOMMON_COMMIT}/nvidia/${file}" "nvidia-runtime/${file}"
		done
		chmod +x nvidia-runtime/fetch-nvidia.sh
		echo "${MIKANCOMMON_COMMIT}" > nvidia-runtime/COMMIT
	fi
	# The list the libraries in place were fetched from is kept beside them, so a list that
	# has changed since fetches them again
	if ! cmp -s nvidia-runtime/runtime.txt onnxruntime/nvidia-runtime.txt; then
		rm -rf onnxruntime/nvidia-licenses
		rm -f "${ONNXRUNTIME_LIB_DIR}"/libcu*.so* "${ONNXRUNTIME_LIB_DIR}"/libnv*.so*
		grep -v '\.nupkg$' nvidia-runtime/runtime.txt > nvidia-runtime/nvidia-only.txt
		nvidia-runtime/fetch-nvidia.sh nvidia-runtime/nvidia-only.txt "${ONNXRUNTIME_LIB_DIR}" onnxruntime/nvidia-licenses
		rm nvidia-runtime/nvidia-only.txt
		cp nvidia-runtime/runtime.txt onnxruntime/nvidia-runtime.txt
	fi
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
