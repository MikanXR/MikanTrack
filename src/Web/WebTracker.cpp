#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include <emscripten.h>

#include "opencv2/core.hpp"
#include "opencv2/imgproc.hpp"

#include "AppConfig.h"
#include "AvatarRig.h"
#include "AvatarSkeleton.h"
#include "AvatarTypes.h"
#include "BodyPoseTypes.h"
#include "CameraMath.h"
#include "FrontCameraTracker.h"
#include "Logger.h"
#include "LoudnessBackend.h"
#include "MouthChain.h"
#include "VrmLoader.h"

// The tracker module's interface to the worker script that hosts it: one
// front-camera tracker, fed frames and read for datagrams. Every function is
// called from the module's one thread. A pointer returned stays valid until
// the next call of the same function, or of mikanTrackPushFrame for a
// frame's datagrams.
namespace
{
constexpr const char* k_logLabel= "WebTracker";

std::unique_ptr<FrontCameraTracker> s_tracker;
std::vector<std::vector<uint8_t>> s_packets;
cv::Mat s_bgrFrame;
std::string s_landmarkText;

// The mouth: the microphone's samples through the chain the desktop's audio
// stage runs, with the loudness model, and its frames paced out to the
// video frames
MouthChain s_mouthChain;
LoudnessBackend s_mouthBackend;
MouthPacer s_mouthPacer;
bool s_bMouthActive= false;
VisemeWeights s_visemes{};
std::vector<MouthChainFrame> s_mouthFrames;
std::vector<MouthChainRun> s_mouthRuns;
std::vector<float> s_mouthFrameValues;

void resetMouth(const AudioConfig& audio)
{
	MouthChainConfig chainConfig;
	chainConfig.gainDb= audio.gainDb;
	chainConfig.gateDbfs= audio.gateDbfs;
	chainConfig.filter.minCutoffHz= smoothingCutoffHz(audio.smoothingMs[(size_t)eMouthModel::Loudness]);
	s_mouthChain.configure(chainConfig);
	s_mouthBackend.reset();
	s_mouthPacer.configure();
	s_bMouthActive= false;
	s_visemes= VisemeWeights{};
}

void initLog()
{
	static bool s_bLogReady= false;
	if (s_bLogReady)
		return;
	s_bLogReady= true;
	// To the worker's console, with no log file
	LoggerSettings loggerSettings= {};
	loggerSettings.min_log_level= LogSeverityLevel::info;
	loggerSettings.enable_console= true;
	log_init(loggerSettings);
}
} // namespace

extern "C"
{
// Starts the tracker. configJson is a project's JSON, or empty for the
// defaults. A project with no lens on its front camera, and every project
// when diagonalFovDegrees is over zero, takes a pinhole of that field of view
// at the frame size given (the default field of view when it is zero).
// modelDir is the model folder as the inference worker resolves it, and
// bodyModelFile the whole-body model's file in it. Returns 1 on success.
EMSCRIPTEN_KEEPALIVE int mikanTrackCreate(const char* configJson, int frameWidth, int frameHeight,
										  double diagonalFovDegrees, const char* modelDir, const char* bodyModelFile)
{
	initLog();
	s_tracker= nullptr;

	AppConfig config;
	if (configJson != nullptr && configJson[0] != '\0' && !config.loadFromJsonString(configJson))
	{
		MIKAN_LOG_ERROR(k_logLabel) << "The project's JSON did not load";
		return 0;
	}
	config.frontCamera.enabled= true;
	if (config.frontCamera.cameraIndex < 0 || config.frontCamera.cameraIndex >= (int)config.cameraCount())
		config.frontCamera.cameraIndex= 0;
	// One provider preference for every model: the inference worker picks
	// each model's provider from its own table
	config.tracking.onnxEp= "gpu";

	IntrinsicsConfig& lens= config.camera((size_t)config.frontCamera.cameraIndex).intrinsics;
	if (!lens.present || diagonalFovDegrees > 0.0)
	{
		const double fovDegrees= diagonalFovDegrees > 0.0 ? diagonalFovDegrees : k_defaultNominalDiagonalFovDegrees;
		if (!createNominalMonoIntrinsics(frameWidth, frameHeight, fovDegrees, lens.intrinsics))
		{
			MIKAN_LOG_ERROR(k_logLabel) << "No lens from a " << frameWidth << "x" << frameHeight << " frame at "
										<< fovDegrees << " degrees";
			return 0;
		}
		lens.present= true;
		lens.source= eIntrinsicsSource::Nominal;
	}

	std::unique_ptr<FrontCameraTracker> tracker= std::make_unique<FrontCameraTracker>();
	if (!tracker->startup(config, modelDir != nullptr ? modelDir : "", bodyModelFile != nullptr ? bodyModelFile : ""))
		return 0;
	s_tracker= std::move(tracker);
	resetMouth(s_tracker->getConfig().audio);
	return 1;
}

EMSCRIPTEN_KEEPALIVE void mikanTrackDestroy()
{
	s_tracker= nullptr;
	s_packets.clear();
}

// The avatar from a VRM file's bytes, with its rig settings as JSON or an
// empty string for the defaults. No texture is decoded. byteCount of zero
// clears the avatar. Returns 1 on success.
EMSCRIPTEN_KEEPALIVE int mikanTrackSetAvatar(const uint8_t* bytes, int byteCount, const char* rigJson)
{
	if (s_tracker == nullptr)
		return 0;
	if (bytes == nullptr || byteCount <= 0)
	{
		s_tracker->setAvatar(FrontCameraTrackerAvatar());
		return 1;
	}

	const VrmLoader::LoadResult loaded= VrmLoader::parse(bytes, (size_t)byteCount, nullptr);
	if (loaded.model == nullptr)
	{
		MIKAN_LOG_ERROR(k_logLabel) << "Avatar load failed: " << loaded.error;
		return 0;
	}
	FrontCameraTrackerAvatar avatar;
	if (rigJson != nullptr && rigJson[0] != '\0')
	{
		std::string error;
		if (!avatarRigFromJson(rigJson, avatar.rig, error))
		{
			MIKAN_LOG_WARNING(k_logLabel) << "Rig settings ignored: " << error;
			avatar.rig= AvatarRigSettings();
		}
	}
	std::vector<std::string> rigWarnings;
	applyRigToModel(avatar.rig, *loaded.model, rigWarnings);
	for (const std::string& warning : rigWarnings)
		MIKAN_LOG_WARNING(k_logLabel) << warning;
	avatar.model= loaded.model;
	avatar.skeleton= std::make_shared<AvatarSkeleton>(*loaded.model);
	for (const std::string& warning : avatar.skeleton->getWarnings())
		MIKAN_LOG_WARNING(k_logLabel) << warning;
	s_tracker->setAvatar(avatar);
	MIKAN_LOG_INFO(k_logLabel) << "Avatar '" << loaded.model->meta.name << "' set";
	return 1;
}

// One frame as RGBA rows, top row first, and its time in milliseconds on
// any steady clock. Returns the count of datagrams the frame made.
EMSCRIPTEN_KEEPALIVE int mikanTrackPushFrame(const uint8_t* rgba, int width, int height, double timestampMs)
{
	if (s_tracker == nullptr || rgba == nullptr || width <= 0 || height <= 0)
		return 0;
	const cv::Mat rgbaFrame(height, width, CV_8UC4, const_cast<uint8_t*>(rgba));
	cv::cvtColor(rgbaFrame, s_bgrFrame, cv::COLOR_RGBA2BGR);

	// The mouth frame due at this frame's time, held until the next is due
	MouthChainFrame mouthFrame;
	if (s_bMouthActive && s_mouthPacer.poll(timestampMs, mouthFrame))
		s_visemes= mouthFrame.frame.weights;
	s_tracker->setVisemes(s_bMouthActive ? &s_visemes : nullptr);
	s_tracker->processFrame(s_bgrFrame, timestampMs, s_packets);
	return (int)s_packets.size();
}

EMSCRIPTEN_KEEPALIVE const uint8_t* mikanTrackPacketData(int packetIndex)
{
	return packetIndex >= 0 && packetIndex < (int)s_packets.size() ? s_packets[(size_t)packetIndex].data() : nullptr;
}

EMSCRIPTEN_KEEPALIVE int mikanTrackPacketSize(int packetIndex)
{
	return packetIndex >= 0 && packetIndex < (int)s_packets.size() ? (int)s_packets[(size_t)packetIndex].size() : 0;
}

// Microphone samples, mono at 16 kHz, in the order captured. The first call
// starts the mouth: from then on each frame carries the visemes of the mouth
// frame due at its time. Returns the count of mouth frames the samples made
// due, which mikanTrackAudioFrames holds.
EMSCRIPTEN_KEEPALIVE int mikanTrackPushAudio(const float* samples, int sampleCount)
{
	if (s_tracker == nullptr || samples == nullptr || sampleCount <= 0)
		return 0;
	s_bMouthActive= true;
	s_mouthFrames.clear();
	s_mouthRuns.clear();
	s_mouthChain.push(samples, (size_t)sampleCount, &s_mouthBackend, s_mouthFrames, s_mouthRuns);
	for (const MouthChainFrame& frame : s_mouthFrames)
		s_mouthPacer.push(frame);
	return (int)s_mouthFrames.size();
}

// The mouth frames of the last mikanTrackPushAudio: per frame its index in
// the stream, then its viseme weights in eViseme order
EMSCRIPTEN_KEEPALIVE const float* mikanTrackAudioFrames()
{
	s_mouthFrameValues.clear();
	for (const MouthChainFrame& frame : s_mouthFrames)
	{
		s_mouthFrameValues.push_back((float)frame.frameIndex);
		s_mouthFrameValues.insert(s_mouthFrameValues.end(), frame.frame.weights.begin(), frame.frame.weights.end());
	}
	return s_mouthFrameValues.data();
}

EMSCRIPTEN_KEEPALIVE int mikanTrackVisemeCount()
{
	return VISEME_COUNT;
}

// The microphone's gain and the level under which the mouth is neutral
EMSCRIPTEN_KEEPALIVE void mikanTrackSetAudioLevels(float gainDb, float gateDbfs)
{
	s_mouthChain.setGainDb(gainDb);
	s_mouthChain.setGateDbfs(gateDbfs);
}

// The microphone has stopped: the frames that follow carry no visemes, and
// the next samples start a new stream
EMSCRIPTEN_KEEPALIVE void mikanTrackStopAudio()
{
	if (s_tracker != nullptr)
		resetMouth(s_tracker->getConfig().audio);
}

// Takes the last frames as the project's neutral. Returns 1 when a torso
// had been solved to take it from.
EMSCRIPTEN_KEEPALIVE int mikanTrackCaptureNeutral()
{
	return s_tracker != nullptr && s_tracker->captureNeutral() ? 1 : 0;
}

// Whether the front-camera retarget solved the last frame
EMSCRIPTEN_KEEPALIVE int mikanTrackLastFrameSolved()
{
	return s_tracker != nullptr && s_tracker->wasLastFrameSolved() ? 1 : 0;
}

// The last frame's body landmarks for a page that draws them: "x y v" per
// landmark in frame pixels with the landmark's visibility, separated by
// spaces, or an empty string when the frame had no body
EMSCRIPTEN_KEEPALIVE const char* mikanTrackBodyLandmarks()
{
	s_landmarkText.clear();
	if (s_tracker == nullptr)
		return s_landmarkText.c_str();
	const BodyPoseObservation& body= s_tracker->getLastResult().body;
	if (!body.valid)
		return s_landmarkText.c_str();
	char entry[64];
	for (int landmarkIndex= 0; landmarkIndex < POSE_LANDMARK_COUNT; ++landmarkIndex)
	{
		snprintf(entry, sizeof(entry), "%.1f %.1f %.2f ", body.imagePoints[landmarkIndex].x,
				 body.imagePoints[landmarkIndex].y, body.visibility[landmarkIndex]);
		s_landmarkText+= entry;
	}
	return s_landmarkText.c_str();
}
}
