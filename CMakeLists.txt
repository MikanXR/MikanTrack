cmake_minimum_required(VERSION 3.22)

# C is only for thirdparty/tinyfiledialogs (a single .c file)
project(MikanTrack VERSION 0.1.3 LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Windows builds with MSVC, Linux with the system GCC, and macOS with Xcode's
# clang. No other platform has a capture backend or a dependency setup.
# Emscripten builds the tracking core and the browser module alone, with no app.
if(EMSCRIPTEN)
elseif(WIN32)
    if(NOT MSVC)
        message(FATAL_ERROR "MikanTrack builds with MSVC on Windows")
    endif()
elseif(APPLE)
    # The AVFoundation capture backend
    enable_language(OBJCXX)
elseif(NOT CMAKE_SYSTEM_NAME STREQUAL "Linux")
    message(FATAL_ERROR "MikanTrack builds on Windows, Linux and macOS, and the web module with Emscripten")
endif()

if(EMSCRIPTEN)
    # The flags OpenCV's WebAssembly build carries too (tools/setup_web.py):
    # every object of a module with shared memory needs atomics, and the
    # exception model has to match across them
    add_compile_options(-Wall -pthread -msimd128 -fwasm-exceptions)
    add_link_options(-pthread -msimd128 -fwasm-exceptions)
elseif(WIN32)
    add_compile_options(/MP /W3)
    add_compile_definitions(NOMINMAX _CRT_SECURE_NO_WARNINGS WIN32_LEAN_AND_MEAN)
else()
    add_compile_options(-Wall)
endif()
add_compile_definitions(GLM_ENABLE_EXPERIMENTAL)

set(ROOT_DIR ${CMAKE_CURRENT_LIST_DIR})
set(DEPS_DIR ${ROOT_DIR}/deps)
set(THIRDPARTY_DIR ${ROOT_DIR}/thirdparty)

# ---------------------------------------------------------------- shared sources
# MikanCommon holds the sources this repo shares with MikanXR: the logger, the
# path, string and OS helpers, the profiler macros, the GLM math helpers, the frame timer, the automation socket and protocol, the OpenCV type converters, the video device
# interfaces, the SHA-256 helper, the Media Foundation, V4L2 and AVFoundation capture backends, and the
# GPU execution provider for ONNX Runtime (DirectML on Windows, CUDA on Linux, CoreML on macOS). It builds no library. Its file lists are compiled
# straight into the exe. The pin is a full commit, so a build is reproducible.
# Setting FETCHCONTENT_SOURCE_DIR_MIKANCOMMON builds against a local checkout
# in its place, and the status line shows which was used.
include(FetchContent)
FetchContent_Declare(
    MikanCommon
    GIT_REPOSITORY "https://github.com/MikanXR/MikanCommon"
    GIT_TAG        "48a298b9f8509c04df2386af648687cf554070e6"
)
FetchContent_MakeAvailable(MikanCommon)
include(${mikancommon_SOURCE_DIR}/cmake/MikanCommonSources.cmake)
message(STATUS "MikanCommon sources: ${mikancommon_SOURCE_DIR}")

# ---------------------------------------------------------------- deps
if(EMSCRIPTEN)
    # OpenCV's core, imgproc and calib3d as static WebAssembly libraries,
    # built into deps-web/opencv by tools/setup_web.py
    set(OpenCV_DIR ${ROOT_DIR}/deps-web/opencv/lib/cmake/opencv4)
    if(NOT EXISTS ${OpenCV_DIR}/OpenCVConfig.cmake)
        message(FATAL_ERROR "OpenCV for WebAssembly not found under deps-web/opencv: run python tools/setup_web.py")
    endif()
    find_package(OpenCV REQUIRED COMPONENTS core imgproc calib3d PATHS ${OpenCV_DIR} NO_DEFAULT_PATH)
elseif(WIN32)
    # SDL2 (prebuilt)
    set(SDL2_DIR ${DEPS_DIR}/SDL2-2.30.10)
    set(SDL2_INCLUDE_DIR ${SDL2_DIR}/include)
    set(SDL2_LIBRARIES ${SDL2_DIR}/lib/x64/SDL2.lib ${SDL2_DIR}/lib/x64/SDL2main.lib)
    set(SDL2_DLL ${SDL2_DIR}/lib/x64/SDL2.dll)

    # GLEW (prebuilt)
    set(GLEW_DIR ${DEPS_DIR}/glew-2.2.0)
    set(GLEW_INCLUDE_DIR ${GLEW_DIR}/include)
    set(GLEW_LIBRARIES ${GLEW_DIR}/lib/Release/x64/glew32.lib)
    set(GLEW_DLL ${GLEW_DIR}/bin/Release/x64/glew32.dll)

    # OpenGL
    set(OPENGL_LIBRARIES opengl32)

    # OpenCV (prebuilt, opencv_world)
    set(OpenCV_DIR ${DEPS_DIR}/opencv/build)
    # The Windows pack's OpenCVConfig.cmake maps MSVC_VERSION to a runtime folder only up to
    # 194x (VS2022) and finds no binaries for the VS2026 compiler. The pack ships vc16 binaries,
    # which toolsets since VS2015 link against, so name them directly for newer compilers.
    if(MSVC_VERSION GREATER_EQUAL 1950 AND NOT DEFINED OpenCV_RUNTIME)
        set(OpenCV_ARCH x64)
        set(OpenCV_RUNTIME vc16)
    endif()
    find_package(OpenCV REQUIRED PATHS ${OpenCV_DIR} NO_DEFAULT_PATH)

    # ONNX Runtime w/ DirectML (from nuget package)
    set(ONNXRUNTIME_DIR ${DEPS_DIR}/onnxruntime)
    set(ONNXRUNTIME_INCLUDE_DIR ${ONNXRUNTIME_DIR}/build/native/include)
    set(ONNXRUNTIME_LIBRARIES ${ONNXRUNTIME_DIR}/runtimes/win-x64/native/onnxruntime.lib)
    set(ONNXRUNTIME_DLL ${ONNXRUNTIME_DIR}/runtimes/win-x64/native/onnxruntime.dll)
    set(DIRECTML_DLL ${DEPS_DIR}/directml/bin/x64-win/DirectML.dll)
elseif(APPLE)
    # SDL2, GLEW and OpenCV, built from source into deps/ by InitialSetup_macOS.sh. Each is
    # named by path and not searched for, so nothing installed on the machine is linked.
    set(SDL2_DIR ${DEPS_DIR}/sdl2/lib/cmake/SDL2)
    find_package(SDL2 REQUIRED CONFIG NO_DEFAULT_PATH)
    set(SDL2_INCLUDE_DIR "")
    set(SDL2_LIBRARIES SDL2::SDL2)

    find_package(GLEW REQUIRED CONFIG PATHS ${DEPS_DIR}/glew/lib/cmake/glew NO_DEFAULT_PATH)
    set(GLEW_INCLUDE_DIR "")
    set(GLEW_LIBRARIES GLEW::glew)

    # The system's OpenGL framework
    find_package(OpenGL REQUIRED)
    set(OPENGL_LIBRARIES OpenGL::GL)

    find_package(Threads REQUIRED)

    find_package(OpenCV REQUIRED PATHS ${DEPS_DIR}/opencv/lib/cmake/opencv4 NO_DEFAULT_PATH)

    # ONNX Runtime from the release archive for Apple silicon, linked by path
    set(ONNXRUNTIME_DIR ${DEPS_DIR}/onnxruntime)
    set(ONNXRUNTIME_INCLUDE_DIR ${ONNXRUNTIME_DIR}/include)
    set(ONNXRUNTIME_LIB_DIR ${ONNXRUNTIME_DIR}/lib)
    set(ONNXRUNTIME_LIBRARIES ${ONNXRUNTIME_LIB_DIR}/libonnxruntime.dylib)
    if(NOT EXISTS ${ONNXRUNTIME_LIBRARIES})
        message(FATAL_ERROR "ONNX Runtime not found under deps/onnxruntime: run InitialSetup_macOS.sh")
    endif()
else()
    # SDL2, built from source into deps/sdl2 by InitialSetup.sh. SDL2_DIR is set here and
    # not searched for, so a build tree configured against another SDL2 moves to this one.
    # The target carries the include folders.
    set(SDL2_DIR ${DEPS_DIR}/sdl2/lib/cmake/SDL2)
    find_package(SDL2 REQUIRED CONFIG NO_DEFAULT_PATH)
    set(SDL2_INCLUDE_DIR "")
    set(SDL2_LIBRARIES SDL2::SDL2)

    # GLEW, OpenGL, libjpeg (the V4L2 backend's Motion-JPEG decoder) and OpenSSL's
    # libcrypto (SHA-256) come from the system packages

    find_package(GLEW REQUIRED)
    set(GLEW_INCLUDE_DIR "")
    set(GLEW_LIBRARIES GLEW::GLEW)

    set(OpenGL_GL_PREFERENCE GLVND)
    find_package(OpenGL REQUIRED)
    set(OPENGL_LIBRARIES OpenGL::GL)

    find_package(JPEG REQUIRED)
    find_package(OpenSSL REQUIRED)
    find_package(Threads REQUIRED)

    # OpenCV, built from source into deps/opencv by InitialSetup.sh
    find_package(OpenCV REQUIRED PATHS ${DEPS_DIR}/opencv/lib/cmake/opencv4 NO_DEFAULT_PATH)

    # ONNX Runtime from the nuget package, linked by path: the CPU package, or the GPU
    # package when InitialSetup.sh ran with --cuda. Both export the same API.
    set(ONNXRUNTIME_DIR ${DEPS_DIR}/onnxruntime)
    set(ONNXRUNTIME_INCLUDE_DIR ${ONNXRUNTIME_DIR}/build/native/include)
    set(ONNXRUNTIME_LIB_DIR ${ONNXRUNTIME_DIR}/runtimes/linux-x64/native)
    set(ONNXRUNTIME_LIBRARIES ${ONNXRUNTIME_LIB_DIR}/libonnxruntime.so)
    if(NOT EXISTS ${ONNXRUNTIME_LIBRARIES})
        message(FATAL_ERROR "ONNX Runtime not found under deps/onnxruntime: run InitialSetup.sh")
    endif()
endif()

# Oculus LipSync native SDK (a manual download under the Oculus SDK License,
# which the setup script cannot fetch). The Oculus mouth model compiles only
# when it is present; without it the Audio panel hides that entry. The SDK
# has no Linux library, and its macOS library is built for x86_64 alone.
set(OVRLIPSYNC_DIR ${DEPS_DIR}/OVRLipSyncNative)
set(MIKANTRACK_OVRLIPSYNC OFF)
if(NOT WIN32)
    message(STATUS "Oculus LipSync SDK: Windows only, the Oculus mouth model is not built")
elseif(EXISTS ${OVRLIPSYNC_DIR}/Include/OVRLipSync.h)
    set(MIKANTRACK_OVRLIPSYNC ON)
    set(OVRLIPSYNC_INCLUDE_DIR ${OVRLIPSYNC_DIR}/Include)
    set(OVRLIPSYNC_LIBRARIES
        optimized ${OVRLIPSYNC_DIR}/Lib/Win64/OVRLipSyncShim.lib
        debug ${OVRLIPSYNC_DIR}/Lib/Win64/OVRLipSyncShimd.lib)
    set(OVRLIPSYNC_DLL ${OVRLIPSYNC_DIR}/Lib/Win64/OVRLipSync.dll)
    message(STATUS "Oculus LipSync SDK found: the Oculus mouth model is built")
else()
    message(STATUS "Oculus LipSync SDK not found under deps/OVRLipSyncNative: the Oculus mouth model is not built")
endif()

# Tracy (instrumented profiler), compiled directly into the exe when asked
# for. The project generation scripts ask for it, so a local build carries
# it. Off by default here: a configure that does not pass the option includes
# no Tracy header and links no Tracy code, which is what a release build
# wants. Nothing is recorded until a viewer connects, and the client listens
# on localhost alone, on a port of its own: Tracy's default belongs to
# whichever program took it first, and another on the machine may carry a
# client of another version.
set(MIKANTRACK_TRACY_PORT 8286)
option(MIKANTRACK_TRACY "Build with the Tracy profiler client" OFF)
set(TRACY_DIR ${THIRDPARTY_DIR}/tracy/public)
set(TRACY_SOURCES)
if(MIKANTRACK_TRACY)
    if(NOT EXISTS ${TRACY_DIR}/TracyClient.cpp)
        message(FATAL_ERROR "MIKANTRACK_TRACY is on and thirdparty/tracy is empty: run git submodule update --init --recursive")
    endif()
    set(TRACY_SOURCES ${TRACY_DIR}/TracyClient.cpp)
    message(STATUS "Tracy profiler client: built in")
endif()

# Header-only submodules
set(GLM_INCLUDE_DIR ${THIRDPARTY_DIR}/glm)
set(NLOHMANN_JSON_INCLUDE_DIR ${THIRDPARTY_DIR}/nlohmann_json/single_include)
set(RWQUEUE_INCLUDE_DIR ${THIRDPARTY_DIR}/readerwriterqueue)
set(CGLTF_INCLUDE_DIR ${THIRDPARTY_DIR}/cgltf)

# ---------------------------------------------------------------- the tracking core
# MikanTrackCore is the part of the tracker with no window, capture device,
# thread or settings folder: the models and their sessions, the trackers, the
# lift, the retarget, the face and mouth stages, the front-camera tracker that
# runs them on one frame, and the stream's encoding with the socket it can
# send on.
# The app links it, and so does any other form of the tracker. Its sources are
# named one by one, so a file added to one of these folders joins the app
# until it is listed here.
set(CORE_SRC
    ${ROOT_DIR}/src/App/AppConfigMapping.cpp
    ${ROOT_DIR}/src/App/FrontCameraTracker.cpp
    ${ROOT_DIR}/src/Vision/BodyHandHints.cpp
    ${ROOT_DIR}/src/Vision/BodyPoseTracker.cpp
    ${ROOT_DIR}/src/Vision/HandLandmarkModel.cpp
    ${ROOT_DIR}/src/Vision/HandRoiQuality.cpp
    ${ROOT_DIR}/src/Vision/HandSideMatch.cpp
    ${ROOT_DIR}/src/Vision/HandTrackingPipeline.cpp
    ${ROOT_DIR}/src/Vision/LumaFlickerTracker.cpp
    ${ROOT_DIR}/src/Vision/OnnxSession.cpp
    ${ROOT_DIR}/src/Vision/PalmDetector.cpp
    ${ROOT_DIR}/src/Vision/PoseDetector.cpp
    ${ROOT_DIR}/src/Vision/RtmPoseModel.cpp
    ${ROOT_DIR}/src/Vision/SsdAnchors.cpp
    ${ROOT_DIR}/src/Tracking/BodyPoseSolver.cpp
    ${ROOT_DIR}/src/Tracking/HandBoneCalibrator.cpp
    ${ROOT_DIR}/src/Tracking/HandFusion.cpp
    ${ROOT_DIR}/src/Tracking/HandPoseModel.cpp
    ${ROOT_DIR}/src/Tracking/HandStateEstimator.cpp
    ${ROOT_DIR}/src/Tracking/LandmarkTo3D.cpp
    ${ROOT_DIR}/src/Tracking/OneEuroFilter.cpp
    ${ROOT_DIR}/src/Tracking/SpaceTransforms.cpp
    ${ROOT_DIR}/src/Osc/OscStreamer.cpp
    ${ROOT_DIR}/src/Osc/OscWriter.cpp
    ${ROOT_DIR}/src/Osc/UdpSocket.cpp
    ${ROOT_DIR}/src/Osc/VmcRetarget.cpp
    ${ROOT_DIR}/src/Face/FaceHead.cpp
    ${ROOT_DIR}/src/Face/FaceTypes.cpp
    ${ROOT_DIR}/src/Face/WebcamBlink.cpp
    ${ROOT_DIR}/src/Face/WebcamFace.cpp
    ${ROOT_DIR}/src/Face/WholeBodyFaceRatios.cpp
    ${ROOT_DIR}/src/FaceExpr/ExprInputTable.cpp
    ${ROOT_DIR}/src/FaceExpr/ExprParameter.cpp
    ${ROOT_DIR}/src/FaceExpr/FaceAutoProfile.cpp
    ${ROOT_DIR}/src/FaceExpr/FaceExprCompiler.cpp
    ${ROOT_DIR}/src/FaceExpr/FaceExprEvaluator.cpp
    ${ROOT_DIR}/src/FaceExpr/FaceExprFunctions.cpp
    ${ROOT_DIR}/src/FaceExpr/FaceExprInputs.cpp
    ${ROOT_DIR}/src/FaceExpr/FaceExprLexer.cpp
    ${ROOT_DIR}/src/FaceExpr/FaceExprParser.cpp
    ${ROOT_DIR}/src/FaceExpr/FaceProfile.cpp
    ${ROOT_DIR}/src/FaceExpr/FaceProfileBinding.cpp
    ${ROOT_DIR}/src/FaceExpr/FaceProfileRunner.cpp
    ${ROOT_DIR}/src/Audio/AudioTypes.cpp
    ${ROOT_DIR}/src/Audio/LipSyncProfile.cpp
    ${ROOT_DIR}/src/Audio/LoudnessBackend.cpp
    ${ROOT_DIR}/src/Audio/MfccBackend.cpp
    ${ROOT_DIR}/src/Audio/MfccFeatures.cpp
    ${ROOT_DIR}/src/Audio/MouthChain.cpp
    ${ROOT_DIR}/src/Audio/MouthFilter.cpp
    ${ROOT_DIR}/src/Audio/MouthWindow.cpp
    ${ROOT_DIR}/src/Audio/VisemeTable.cpp
    ${ROOT_DIR}/src/Audio/VisemeTypes.cpp
    ${ROOT_DIR}/src/Avatar/AvatarJson.cpp
    ${ROOT_DIR}/src/Avatar/AvatarRetarget.cpp
    ${ROOT_DIR}/src/Avatar/AvatarRetargetMath.cpp
    ${ROOT_DIR}/src/Avatar/AvatarRig.cpp
    ${ROOT_DIR}/src/Avatar/AvatarSkeleton.cpp
    ${ROOT_DIR}/src/Avatar/AvatarTypes.cpp
    ${ROOT_DIR}/src/Avatar/FrontCameraRetarget.cpp
    ${ROOT_DIR}/src/Avatar/LossStage.cpp
    ${ROOT_DIR}/src/Avatar/RetargetChains.cpp
    ${ROOT_DIR}/src/Avatar/RetargetStage.cpp
    ${ROOT_DIR}/src/Avatar/SourcePoseInputs.cpp
    ${ROOT_DIR}/src/Avatar/VrmLoader.cpp
)
# The folders the core's sources include from
set(CORE_INCLUDE_DIRS
    ${ROOT_DIR}/src
    ${ROOT_DIR}/src/App
    ${ROOT_DIR}/src/Utility
    ${ROOT_DIR}/src/Math
    ${MIKAN_COMMON_UTILITY_INCLUDE_DIR}
    ${MIKAN_COMMON_COREAPP_INCLUDE_DIR}
    ${MIKAN_COMMON_MATH_INCLUDE_DIR}
    ${MIKAN_COMMON_OPENCV_INCLUDE_DIR}
    ${MIKAN_COMMON_ONNX_INCLUDE_DIR}
    ${ROOT_DIR}/src/Vision
    ${ROOT_DIR}/src/Tracking
    ${ROOT_DIR}/src/Osc
    ${ROOT_DIR}/src/Face
    ${ROOT_DIR}/src/FaceExpr
    ${ROOT_DIR}/src/Audio
    ${ROOT_DIR}/src/Avatar
    ${OpenCV_INCLUDE_DIRS}
    ${GLM_INCLUDE_DIR}
    ${NLOHMANN_JSON_INCLUDE_DIR}
    ${CGLTF_INCLUDE_DIR}
)

# ---------------------------------------------------------------- the web module
# The tracker for a browser: the core with the session that reaches the page's
# inference worker in place of ONNX Runtime, and mikantrack_web, the module a
# worker script loads. Nothing of the app is configured.
if(EMSCRIPTEN)
    set(WEB_CORE_SRC ${CORE_SRC})
    list(REMOVE_ITEM WEB_CORE_SRC ${ROOT_DIR}/src/Vision/OnnxSession.cpp)
    # The shared sources that need no system library: the hash, the driver
    # probe and the execution provider stay out
    add_library(MikanTrackCore STATIC
        ${WEB_CORE_SRC}
        ${ROOT_DIR}/src/Web/OnnxSessionWeb.cpp
        ${MIKAN_COMMON_UTILITY_INCLUDE_DIR}/OSUtils.cpp
        ${MIKAN_COMMON_UTILITY_INCLUDE_DIR}/PathUtils.cpp
        ${MIKAN_COMMON_UTILITY_INCLUDE_DIR}/StringUtils.cpp
        ${MIKAN_COMMON_COREAPP_INCLUDE_DIR}/Logger.cpp
        ${MIKAN_COMMON_MATH_SOURCES}
        ${MIKAN_COMMON_OPENCV_SOURCES}
    )
    target_include_directories(MikanTrackCore PUBLIC ${CORE_INCLUDE_DIRS})
    target_link_libraries(MikanTrackCore PUBLIC ${OpenCV_LIBS})
    target_compile_definitions(MikanTrackCore PUBLIC
        MIKAN_PROJECTS_FOLDER_NAME="MikanTrack"
        MIKAN_FONT_FOLDER_NAME="fonts")

    # The project's JSON is read by the app's own AppConfig.cpp, and a known
    # webcam's lens by its webcam table
    add_executable(mikantrack_web
        ${ROOT_DIR}/src/Web/WebTracker.cpp
        ${ROOT_DIR}/src/App/AppConfig.cpp
        ${ROOT_DIR}/src/Calibration/WebcamIntrinsicsTable.cpp
    )
    target_include_directories(mikantrack_web PRIVATE ${ROOT_DIR}/src/Calibration)
    target_link_libraries(mikantrack_web PRIVATE MikanTrackCore)
    # An ES module with no main, for a worker. The memory is shared (the
    # thread flags) and exported so the inference worker reads and writes it.
    target_link_options(mikantrack_web PRIVATE
        --no-entry
        -sMODULARIZE=1
        -sEXPORT_ES6=1
        -sENVIRONMENT=worker
        -sINITIAL_MEMORY=268435456
        -sALLOW_MEMORY_GROWTH=1
        -sMAXIMUM_MEMORY=2147483648
        -sSTACK_SIZE=1048576
        -sEXPORTED_FUNCTIONS=_malloc,_free
        -sEXPORTED_RUNTIME_METHODS=wasmMemory,HEAPU8,UTF8ToString,stringToNewUTF8
    )
    set_target_properties(mikantrack_web PROPERTIES SUFFIX ".mjs")
    return()
endif()

# Dear ImGui (docking branch), compiled directly into the exe
set(IMGUI_DIR ${THIRDPARTY_DIR}/imgui)
set(IMGUI_SOURCES
    ${IMGUI_DIR}/imgui.cpp
    ${IMGUI_DIR}/imgui_demo.cpp
    ${IMGUI_DIR}/imgui_draw.cpp
    ${IMGUI_DIR}/imgui_tables.cpp
    ${IMGUI_DIR}/imgui_widgets.cpp
    ${IMGUI_DIR}/misc/cpp/imgui_stdlib.cpp
    ${IMGUI_DIR}/backends/imgui_impl_sdl2.cpp
    ${IMGUI_DIR}/backends/imgui_impl_opengl3.cpp
)

# ImPlot (plots over Dear ImGui), compiled directly into the exe. Its demo is
# left out.
set(IMPLOT_DIR ${THIRDPARTY_DIR}/implot)
set(IMPLOT_SOURCES
    ${IMPLOT_DIR}/implot.cpp
    ${IMPLOT_DIR}/implot_items.cpp
)

# ImGuizmo (the scene's view cube and transform gizmo over Dear ImGui),
# compiled directly into the exe. Only the gizmo source is built.
set(IMGUIZMO_DIR ${THIRDPARTY_DIR}/ImGuizmo/src)
set(IMGUIZMO_SOURCES ${IMGUIZMO_DIR}/ImGuizmo.cpp ${IMGUIZMO_DIR}/ImGuizmo.h)

# tinyfiledialogs (native file dialogs), compiled directly into the exe
set(TINYFD_DIR ${THIRDPARTY_DIR}/tinyfiledialogs)
set(TINYFD_SOURCES ${TINYFD_DIR}/tinyfiledialogs.c ${TINYFD_DIR}/tinyfiledialogs.h)

# ---------------------------------------------------------------- branding
# The folder the app icon and the splash image are taken from. The repository
# carries a generic set. An official build supplies the MikanTrack set, which
# is not part of this repository, either by path or as a checkout at
# branding/official.
set(MIKAN_BRANDING_DIR "" CACHE PATH "Folder holding icon.ico, icon.png and splash.png. Empty selects branding/official/mikantrack when it holds this platform's icon, else branding/generic")

# The icon file this platform's build takes, which the official folder must hold to be
# chosen. A checkout of the official set from before it carried the PNG icon falls back
# to the generic set on Linux.
if(WIN32)
    set(MIKAN_BRANDING_PLATFORM_ICON "icon.ico")
else()
    set(MIKAN_BRANDING_PLATFORM_ICON "icon.png")
endif()
set(MIKAN_BRANDING_OFFICIAL_DIR "${ROOT_DIR}/branding/official/mikantrack")

if(MIKAN_BRANDING_DIR)
    set(MIKAN_BRANDING_PATH "${MIKAN_BRANDING_DIR}")
elseif(EXISTS "${MIKAN_BRANDING_OFFICIAL_DIR}/${MIKAN_BRANDING_PLATFORM_ICON}")
    set(MIKAN_BRANDING_PATH "${MIKAN_BRANDING_OFFICIAL_DIR}")
else()
    if(EXISTS "${MIKAN_BRANDING_OFFICIAL_DIR}")
        message(STATUS "Branding: ${MIKAN_BRANDING_OFFICIAL_DIR} has no ${MIKAN_BRANDING_PLATFORM_ICON}, so the generic set is used")
    endif()
    set(MIKAN_BRANDING_PATH "${ROOT_DIR}/branding/generic")
endif()
file(TO_CMAKE_PATH "${MIKAN_BRANDING_PATH}" MIKAN_BRANDING_PATH)

set(MIKAN_BRANDING_ICON "${MIKAN_BRANDING_PATH}/icon.ico")
set(MIKAN_BRANDING_SPLASH "${MIKAN_BRANDING_PATH}/splash.png")
# The icon a Linux or macOS window takes, which SDL is handed as pixels. A
# Windows exe takes icon.ico.
set(MIKAN_BRANDING_ICON_PNG "${MIKAN_BRANDING_PATH}/icon.png")

set(MIKAN_BRANDING_FILES "${MIKAN_BRANDING_SPLASH}")
if(WIN32)
    list(APPEND MIKAN_BRANDING_FILES "${MIKAN_BRANDING_ICON}")
else()
    list(APPEND MIKAN_BRANDING_FILES "${MIKAN_BRANDING_ICON_PNG}")
endif()
foreach(BRANDING_FILE ${MIKAN_BRANDING_FILES})
    if(NOT EXISTS "${BRANDING_FILE}")
        message(FATAL_ERROR "Branding file not found: ${BRANDING_FILE}")
    endif()
endforeach()

message(STATUS "Branding: ${MIKAN_BRANDING_PATH}")

# Both images are compiled into the executable, so nothing of the branding is
# copied beside it. On Windows this resource script does it, the icon as the
# app icon and the splash image as raw data the app decodes at startup. On
# Linux and macOS a generated source file holds both PNG files as byte arrays,
# rebuilt when either file changes.
set(WINAPP_RESOURCES_RC)
set(MIKAN_BRANDING_GENERATED_SRC)
if(WIN32)
    set(WINAPP_RESOURCES_RC ${CMAKE_CURRENT_BINARY_DIR}/winapp_resources.rc)
    configure_file(${ROOT_DIR}/src/winapp_resources.rc.in ${WINAPP_RESOURCES_RC} @ONLY)
else()
    set(MIKAN_BRANDING_GENERATED_SRC ${CMAKE_CURRENT_BINARY_DIR}/BrandingImages.generated.cpp)
    add_custom_command(
        OUTPUT ${MIKAN_BRANDING_GENERATED_SRC}
        COMMAND ${CMAKE_COMMAND}
            "-DSPLASH=${MIKAN_BRANDING_SPLASH}"
            "-DICON=${MIKAN_BRANDING_ICON_PNG}"
            "-DOUTPUT=${MIKAN_BRANDING_GENERATED_SRC}"
            -P ${ROOT_DIR}/tools/EmbedBrandingImages.cmake
        DEPENDS
            ${MIKAN_BRANDING_SPLASH}
            ${MIKAN_BRANDING_ICON_PNG}
            ${ROOT_DIR}/tools/EmbedBrandingImages.cmake
        COMMENT "Embedding the branding images"
        VERBATIM)
endif()

# ---------------------------------------------------------------- sources
file(GLOB APP_SRC          ${ROOT_DIR}/src/App/*.h          ${ROOT_DIR}/src/App/*.cpp)
file(GLOB AUTOMATION_SRC   ${ROOT_DIR}/src/Automation/*.h   ${ROOT_DIR}/src/Automation/*.cpp)
file(GLOB UTILITY_SRC      ${ROOT_DIR}/src/Utility/*.h      ${ROOT_DIR}/src/Utility/*.cpp)
file(GLOB MATH_SRC         ${ROOT_DIR}/src/Math/*.h         ${ROOT_DIR}/src/Math/*.cpp)
file(GLOB VIDEO_SRC        ${ROOT_DIR}/src/Video/*.h        ${ROOT_DIR}/src/Video/*.cpp)
file(GLOB IMU_SRC          ${ROOT_DIR}/src/Imu/*.h          ${ROOT_DIR}/src/Imu/*.cpp)
# Apple Clang 17 at -O3 turns the hinge axis of the mounting solve into NaN, in the copy of
# imuDominantRotationAxis it inlines into imuSolveMountingFromMotions. Apple Clang 21
# compiles it correctly, and the versions between the two are not measured. The file
# compiles correctly without the SLP vectorizer, and --test-imufilter's two-motion case
# fails where it does not.
if(CMAKE_CXX_COMPILER_ID STREQUAL "AppleClang" AND CMAKE_CXX_COMPILER_VERSION VERSION_LESS 21)
    set_source_files_properties(${ROOT_DIR}/src/Imu/ImuMountingMath.cpp
        PROPERTIES COMPILE_OPTIONS "-fno-slp-vectorize")
endif()
# The Joy-Con backend's transport and enumeration are per platform: the Win32
# files read the Windows HID API, the Linux files the hidraw nodes, and the Mac
# files IOKit's HID devices
file(GLOB IMU_JOYCON_SRC   ${ROOT_DIR}/src/Imu/Joycon/*.h   ${ROOT_DIR}/src/Imu/Joycon/*.cpp)
if(WIN32)
    list(FILTER IMU_JOYCON_SRC EXCLUDE REGEX "(Linux|Mac)\\.cpp$")
elseif(APPLE)
    list(FILTER IMU_JOYCON_SRC EXCLUDE REGEX "(Win32|Linux)\\.cpp$")
else()
    list(FILTER IMU_JOYCON_SRC EXCLUDE REGEX "(Win32|Mac)\\.cpp$")
endif()
file(GLOB CALIBRATION_SRC  ${ROOT_DIR}/src/Calibration/*.h  ${ROOT_DIR}/src/Calibration/*.cpp)
file(GLOB VISION_SRC       ${ROOT_DIR}/src/Vision/*.h       ${ROOT_DIR}/src/Vision/*.cpp)
file(GLOB TRACKING_SRC     ${ROOT_DIR}/src/Tracking/*.h     ${ROOT_DIR}/src/Tracking/*.cpp)
file(GLOB OSC_SRC          ${ROOT_DIR}/src/Osc/*.h          ${ROOT_DIR}/src/Osc/*.cpp)
file(GLOB FACE_SRC         ${ROOT_DIR}/src/Face/*.h         ${ROOT_DIR}/src/Face/*.cpp)
file(GLOB FACEEXPR_SRC     ${ROOT_DIR}/src/FaceExpr/*.h     ${ROOT_DIR}/src/FaceExpr/*.cpp)
file(GLOB AUDIO_SRC        ${ROOT_DIR}/src/Audio/*.h        ${ROOT_DIR}/src/Audio/*.cpp)
file(GLOB AVATAR_SRC       ${ROOT_DIR}/src/Avatar/*.h       ${ROOT_DIR}/src/Avatar/*.cpp)
file(GLOB RENDER_SRC       ${ROOT_DIR}/src/Render/*.h       ${ROOT_DIR}/src/Render/*.cpp)
file(GLOB PIPELINE_SRC     ${ROOT_DIR}/src/Pipeline/*.h     ${ROOT_DIR}/src/Pipeline/*.cpp)
file(GLOB UI_SRC           ${ROOT_DIR}/src/UI/*.h           ${ROOT_DIR}/src/UI/*.cpp)
file(GLOB TESTS_SRC        ${ROOT_DIR}/src/Tests/*.h        ${ROOT_DIR}/src/Tests/*.cpp)

# The shared sets the core compiles. The app compiles the rest.
set(CORE_MIKAN_COMMON_SRC
    ${MIKAN_COMMON_UTILITY_SOURCES}
    ${MIKAN_COMMON_COREAPP_SOURCES}
    ${MIKAN_COMMON_MATH_SOURCES}
    ${MIKAN_COMMON_OPENCV_SOURCES}
    ${MIKAN_COMMON_ONNX_SOURCES}
)
# What stays with the app of the folders the core draws on
foreach(appSources APP_SRC VISION_SRC TRACKING_SRC OSC_SRC FACE_SRC FACEEXPR_SRC AUDIO_SRC AVATAR_SRC)
    list(REMOVE_ITEM ${appSources} ${CORE_SRC})
endforeach()

set(MIKAN_COMMON_SRC
    ${MIKAN_COMMON_APP_SOURCES}
    ${MIKAN_COMMON_CALIBRATION_SOURCES}
    ${MIKAN_COMMON_VIDEO_SOURCES}
)
# The capture backend: Media Foundation on Windows, V4L2 on Linux, AVFoundation on macOS
if(WIN32)
    list(APPEND MIKAN_COMMON_SRC ${MIKAN_COMMON_WMFVIDEO_SOURCES})
    set(MIKAN_COMMON_CAPTURE_INCLUDE_DIR ${MIKAN_COMMON_WMFVIDEO_INCLUDE_DIR})
elseif(APPLE)
    list(APPEND MIKAN_COMMON_SRC ${MIKAN_COMMON_AVFVIDEO_SOURCES})
    set(MIKAN_COMMON_CAPTURE_INCLUDE_DIR ${MIKAN_COMMON_AVFVIDEO_INCLUDE_DIR})
    set_source_files_properties(${MIKAN_COMMON_AVFVIDEO_OBJCXX_SOURCES} PROPERTIES COMPILE_OPTIONS "-fobjc-arc")
else()
    list(APPEND MIKAN_COMMON_SRC ${MIKAN_COMMON_V4L2VIDEO_SOURCES})
    set(MIKAN_COMMON_CAPTURE_INCLUDE_DIR ${MIKAN_COMMON_V4L2VIDEO_INCLUDE_DIR})
endif()

add_library(MikanTrackCore STATIC ${CORE_SRC} ${CORE_MIKAN_COMMON_SRC} ${TRACY_SOURCES})
target_include_directories(MikanTrackCore PUBLIC ${CORE_INCLUDE_DIRS})
# The session wrapper is the one file that names the inference runtime
target_include_directories(MikanTrackCore PRIVATE ${ONNXRUNTIME_INCLUDE_DIR})
target_link_libraries(MikanTrackCore PUBLIC
    ${OpenCV_LIBS}
    ${ONNXRUNTIME_LIBRARIES}
    # The shared utility set (SHA-256 of the loaded avatar file)
    ${MIKAN_COMMON_UTILITY_LIBS}
    # The shared GPU execution provider (DXGI names the DirectML adapter)
    ${MIKAN_COMMON_ONNX_LIBS}
)
if(WIN32)
    # The stream's socket
    target_link_libraries(MikanTrackCore PUBLIC ws2_32)
endif()
# The two folder names the shared PathUtils leaves to the application: the
# projects folder under Documents and the font folder under resources
target_compile_definitions(MikanTrackCore PUBLIC
    MIKAN_PROJECTS_FOLDER_NAME="MikanTrack"
    MIKAN_FONT_FOLDER_NAME="fonts")
# MIKAN_TRACY is the definition the shared profiler macros test
if(MIKANTRACK_TRACY)
    target_compile_definitions(MikanTrackCore PUBLIC
        MIKAN_TRACY TRACY_ENABLE TRACY_ON_DEMAND TRACY_ONLY_LOCALHOST TRACY_NO_BROADCAST
        TRACY_DATA_PORT=${MIKANTRACK_TRACY_PORT})
    target_include_directories(MikanTrackCore PUBLIC ${TRACY_DIR})
    if(WIN32)
        target_link_libraries(MikanTrackCore PUBLIC dbghelp)
    else()
        target_link_libraries(MikanTrackCore PUBLIC ${CMAKE_DL_LIBS} Threads::Threads)
    endif()
endif()

# WIN32 makes the Windows exe a GUI subsystem program, with no console window attached.
# MACOSX_BUNDLE makes the macOS one MikanTrack.app, which is what macOS asks the user about
# the camera and the microphone for, and what Finder starts.
set(MIKANTRACK_EXE_KIND)
set(MIKANTRACK_BUNDLE_ICON)
if(WIN32)
    set(MIKANTRACK_EXE_KIND WIN32)
elseif(APPLE)
    set(MIKANTRACK_EXE_KIND MACOSX_BUNDLE)
    set(MIKANTRACK_BUNDLE_ICON ${CMAKE_CURRENT_BINARY_DIR}/MikanTrack.icns)
    add_custom_command(
        OUTPUT ${MIKANTRACK_BUNDLE_ICON}
        COMMAND sips -s format icns ${MIKAN_BRANDING_ICON_PNG} --out ${MIKANTRACK_BUNDLE_ICON}
        DEPENDS ${MIKAN_BRANDING_ICON_PNG}
        COMMENT "Converting the branding icon for the application bundle"
        VERBATIM)
    set_source_files_properties(${MIKANTRACK_BUNDLE_ICON} PROPERTIES MACOSX_PACKAGE_LOCATION "Resources")
endif()

add_executable(MikanTrack ${MIKANTRACK_EXE_KIND}
    ${ROOT_DIR}/src/main.cpp
    ${WINAPP_RESOURCES_RC}
    ${MIKANTRACK_BUNDLE_ICON}
    ${MIKAN_BRANDING_GENERATED_SRC}
    ${APP_SRC}
    ${AUTOMATION_SRC}
    ${UTILITY_SRC}
    ${MATH_SRC}
    ${MIKAN_COMMON_SRC}
    ${VIDEO_SRC}
    ${IMU_SRC}
    ${IMU_JOYCON_SRC}
    ${CALIBRATION_SRC}
    ${VISION_SRC}
    ${TRACKING_SRC}
    ${OSC_SRC}
    ${FACE_SRC}
    ${FACEEXPR_SRC}
    ${AUDIO_SRC}
    ${AVATAR_SRC}
    ${RENDER_SRC}
    ${PIPELINE_SRC}
    ${UI_SRC}
    ${TESTS_SRC}
    ${IMGUI_SOURCES}
    ${IMPLOT_SOURCES}
    ${IMGUIZMO_SOURCES}
    ${TINYFD_SOURCES}
)

source_group(TREE ${ROOT_DIR}/src PREFIX "src" FILES
    ${APP_SRC} ${AUTOMATION_SRC} ${UTILITY_SRC} ${MATH_SRC} ${VIDEO_SRC}
    ${IMU_SRC} ${IMU_JOYCON_SRC}
    ${CALIBRATION_SRC} ${VISION_SRC} ${TRACKING_SRC}
    ${OSC_SRC} ${FACE_SRC} ${FACEEXPR_SRC} ${AUDIO_SRC} ${AVATAR_SRC} ${RENDER_SRC} ${PIPELINE_SRC} ${UI_SRC} ${TESTS_SRC} ${ROOT_DIR}/src/main.cpp)
source_group(TREE ${MIKAN_COMMON_ROOT_DIR}/src PREFIX "MikanCommon" FILES ${MIKAN_COMMON_SRC})
source_group("thirdparty\\imgui" FILES ${IMGUI_SOURCES})
source_group("thirdparty\\implot" FILES ${IMPLOT_SOURCES})
source_group("thirdparty\\ImGuizmo" FILES ${IMGUIZMO_SOURCES})
source_group("thirdparty\\tinyfiledialogs" FILES ${TINYFD_SOURCES})
source_group("thirdparty\\tracy" FILES ${TRACY_SOURCES})

target_include_directories(MikanTrack PRIVATE
    ${ROOT_DIR}/src
    ${ROOT_DIR}/src/App
    ${ROOT_DIR}/src/Automation
    ${ROOT_DIR}/src/Utility
    ${ROOT_DIR}/src/Math
    ${ROOT_DIR}/src/Video
    ${MIKAN_COMMON_UTILITY_INCLUDE_DIR}
    ${MIKAN_COMMON_COREAPP_INCLUDE_DIR}
    ${MIKAN_COMMON_MATH_INCLUDE_DIR}
    ${MIKAN_COMMON_APP_INCLUDE_DIR}
    ${MIKAN_COMMON_OPENCV_INCLUDE_DIR}
    ${MIKAN_COMMON_CALIBRATION_INCLUDE_DIR}
    ${MIKAN_COMMON_VIDEO_INCLUDE_DIR}
    ${MIKAN_COMMON_ONNX_INCLUDE_DIR}
    ${MIKAN_COMMON_CAPTURE_INCLUDE_DIR}
    ${ROOT_DIR}/src/Imu
    ${ROOT_DIR}/src/Imu/Joycon
    ${ROOT_DIR}/src/Calibration
    ${ROOT_DIR}/src/Vision
    ${ROOT_DIR}/src/Tracking
    ${ROOT_DIR}/src/Osc
    ${ROOT_DIR}/src/Face
    ${ROOT_DIR}/src/FaceExpr
    ${ROOT_DIR}/src/Audio
    ${ROOT_DIR}/src/Avatar
    ${ROOT_DIR}/src/Render
    ${ROOT_DIR}/src/Pipeline
    ${ROOT_DIR}/src/UI
    ${ROOT_DIR}/src/Tests
    ${SDL2_INCLUDE_DIR}
    ${GLEW_INCLUDE_DIR}
    ${OpenCV_INCLUDE_DIRS}
    ${ONNXRUNTIME_INCLUDE_DIR}
    ${GLM_INCLUDE_DIR}
    ${NLOHMANN_JSON_INCLUDE_DIR}
    ${RWQUEUE_INCLUDE_DIR}
    ${CGLTF_INCLUDE_DIR}
    ${IMGUI_DIR}
    ${IMGUI_DIR}/backends
    ${IMPLOT_DIR}
    ${IMGUIZMO_DIR}
    ${TINYFD_DIR}
)

target_link_libraries(MikanTrack PRIVATE
    MikanTrackCore
    ${SDL2_LIBRARIES}
    ${GLEW_LIBRARIES}
    ${OPENGL_LIBRARIES}
)

if(WIN32)
    target_link_libraries(MikanTrack PRIVATE
        # Media Foundation (webcam capture)
        mfplat mf mfuuid mfreadwrite wmcodecdspuuid
        # HID (Joy-Con / IMU devices over Bluetooth)
        hid setupapi
        # misc win32
        winmm shlwapi ws2_32
        # common dialogs (tinyfiledialogs)
        comdlg32 ole32
    )
elseif(APPLE)
    target_link_libraries(MikanTrack PRIVATE
        # AVFoundation capture
        ${MIKAN_COMMON_AVFVIDEO_LIBS}
        # The Joy-Con backend's HID devices
        "-framework IOKit"
        "-framework CoreFoundation"
        Threads::Threads
    )

    # The bundle goes to build/bin, with the files the binary runs with inside it. The
    # build tree runs in place: CMake adds the deps/ library folders to the build run path.
    set_target_properties(MikanTrack PROPERTIES
        RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/bin
        MACOSX_BUNDLE_INFO_PLIST ${ROOT_DIR}/src/mac/Info.plist.in)
else()
    target_link_libraries(MikanTrack PRIVATE
        # V4L2 capture (libjpeg decodes the Motion-JPEG modes)
        ${MIKAN_COMMON_V4L2VIDEO_LIBS}
        Threads::Threads
    )

    # The binary and the files it runs with go to build/bin. The build tree
    # runs in place: CMake adds the deps/ library folders to the build run path
    # beside the binary's own folder.
    set_target_properties(MikanTrack PROPERTIES
        RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/bin
        BUILD_RPATH "$ORIGIN")

    # The run path is written as DT_RPATH rather than DT_RUNPATH. The loader applies an
    # executable's DT_RPATH to the dependencies of every library that carries no run path
    # of its own, which is how a release folder's distro libraries, which carry none, find
    # the libraries bundled beside them.
    target_link_options(MikanTrack PRIVATE "LINKER:--disable-new-dtags")
endif()

# ImGui GL loader: use GLEW (already linked) instead of the built-in loader
target_compile_definitions(MikanTrack PRIVATE IMGUI_IMPL_OPENGL_LOADER_GLEW GLEW_NO_GLU)

if(MIKANTRACK_OVRLIPSYNC)
    target_compile_definitions(MikanTrack PRIVATE MIKANTRACK_OVRLIPSYNC)
    target_include_directories(MikanTrack PRIVATE ${OVRLIPSYNC_INCLUDE_DIR})
    target_link_libraries(MikanTrack PRIVATE ${OVRLIPSYNC_LIBRARIES})
    add_custom_command(TARGET MikanTrack POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy_if_different ${OVRLIPSYNC_DLL} $<TARGET_FILE_DIR:MikanTrack>
    )
endif()

set_property(TARGET MikanTrack PROPERTY VS_DEBUGGER_WORKING_DIRECTORY "$<TARGET_FILE_DIR:MikanTrack>")
set_property(DIRECTORY ${CMAKE_CURRENT_LIST_DIR} PROPERTY VS_STARTUP_PROJECT MikanTrack)

# ---------------------------------------------------------------- post-build copies
if(WIN32)
    add_custom_command(TARGET MikanTrack POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy_if_different ${SDL2_DLL} $<TARGET_FILE_DIR:MikanTrack>
        COMMAND ${CMAKE_COMMAND} -E copy_if_different ${GLEW_DLL} $<TARGET_FILE_DIR:MikanTrack>
        COMMAND ${CMAKE_COMMAND} -E copy_if_different ${ONNXRUNTIME_DLL} $<TARGET_FILE_DIR:MikanTrack>
        COMMAND ${CMAKE_COMMAND} -E copy_if_different ${DIRECTML_DLL} $<TARGET_FILE_DIR:MikanTrack>
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
            ${OpenCV_DIR}/x64/vc16/bin/opencv_world4100$<$<CONFIG:Debug>:d>.dll
            $<TARGET_FILE_DIR:MikanTrack>
    )
endif()
# The models and resources sit beside the binary, or in the Resources folder of the bundle
if(APPLE)
    set(MIKANTRACK_DATA_DIR $<TARGET_BUNDLE_CONTENT_DIR:MikanTrack>/Resources)
else()
    set(MIKANTRACK_DATA_DIR $<TARGET_FILE_DIR:MikanTrack>)
endif()
add_custom_command(TARGET MikanTrack POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy_directory ${ROOT_DIR}/models ${MIKANTRACK_DATA_DIR}/models
    COMMAND ${CMAKE_COMMAND} -E copy_directory ${ROOT_DIR}/resources ${MIKANTRACK_DATA_DIR}/resources
)
