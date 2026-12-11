#pragma once

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "AppConfig.h"
#include "AvatarRig.h"
#include "BodyPoseTracker.h"
#include "FaceProfileRunner.h"
#include "FrontCameraRetarget.h"
#include "HandTrackingPipeline.h"
#include "LandmarkTo3D.h"
#include "OscStreamer.h"
#include "RetargetChains.h"
#include "RetargetStage.h"
#include "TrackingTypes.h"
#include "VisemeTypes.h"
#include "WebcamBlink.h"
#include "WebcamFace.h"

class AvatarSkeleton;
struct AvatarModel;
namespace cv
{
class Mat;
}

// The avatar the tracker solves onto: the model with its rig applied, the
// skeleton made from it, and what the stream announces of the file
struct FrontCameraTrackerAvatar
{
	std::shared_ptr<const AvatarModel> model;
	std::shared_ptr<const AvatarSkeleton> skeleton;
	AvatarRigSettings rig;
	// Announced as /VMC/Ext/VRM. An empty path announces nothing.
	std::string path;
	std::string title;
	std::string sha256;
};

// A front-camera project's tracking as one object with no thread, capture
// device, recorder or socket: an undistorted frame in, the frame's VMC
// datagrams out. It runs the stages a front-camera project's vision thread
// runs, in its order: the hand pipeline seeded from the last body observation,
// the whole-body tracker, the hand side correction, the lift, the webcam face
// and the Blink stage, the face profile, the front-camera retarget, and the
// stream's encoding. A form of the tracker with no desktop app around it
// drives this, as does a tool that replays a take's raw frames through it.
//
// Not thread safe: every call comes from the one thread that runs the models.
class FrontCameraTracker
{
public:
	// The project is read as a front-camera project on config.frontCamera's
	// camera, whose profile carries the lens. modelDir holds the four model
	// files. wholeBodyModelFile names the whole-body model in it, or is empty
	// for the tracker's own. Returns false when a model does not load or the
	// camera has no lens.
	bool startup(const AppConfig& config, const std::string& modelDir, const std::string& wholeBodyModelFile= "");

	// A new project state under the running models: the lens, the tracking
	// settings, the front-camera settings and its neutral
	void setConfig(const AppConfig& config);
	const AppConfig& getConfig() const { return m_config; }

	// The avatar to solve onto, or an empty one for none. Without a skeleton
	// a frame streams its face alone.
	void setAvatar(const FrontCameraTrackerAvatar& avatar);

	// The mouth's visemes for the frames that follow, or none
	void setVisemes(const VisemeWeights* weights);

	// One undistorted BGR frame, its time in milliseconds on any steady
	// clock. outPackets receives the frame's datagrams, each a complete OSC
	// bundle.
	void processFrame(const cv::Mat& bgrFrame, double timestampMs, std::vector<std::vector<uint8_t>>& outPackets);

	// A step with no camera frame, its time on the same clock: the mouth's
	// visemes and the face profile stream as they do on a frame nobody is in,
	// so a performer with the camera off still speaks.
	void processWithoutFrame(double timestampMs, std::vector<std::vector<uint8_t>>& outPackets);

	// Takes the solver's filtered measurements and the face's rest over the
	// last frames as the project's neutral, and applies it. False when no
	// torso has been solved yet.
	bool captureNeutral();

	// What the last frame made
	const TrackingFrameResult& getLastResult() const { return m_lastResult; }
	const RetargetResult& getLastRetarget() const { return m_retarget; }
	bool wasLastFrameSolved() const { return m_bLastFrameSolved; }

private:
	const CameraProfile& frontProfile() const { return m_config.camera((size_t)m_config.frontCamera.cameraIndex); }
	void applyLens();
	// The stages after the camera's own: the face, the retarget and the
	// stream's encoding. bHasFrame is false for a step with no camera frame,
	// which the front-camera retarget has nothing to solve from.
	void finishFrame(TrackingFrameResult& result, bool bHasFrame, std::vector<std::vector<uint8_t>>& outPackets);
	void applyRetargetAndStream();
	void seedBodyHandHints();

	AppConfig m_config;
	FrontCameraTrackerAvatar m_avatar;

	HandTrackingPipeline m_pipeline;
	BodyPoseTracker m_bodyPoseTracker;
	LandmarkTo3D m_landmarkTo3D;
	int m_hintCooldownFrames= 0;
	int64_t m_frameIndex= 0;

	bool m_bVisemesPresent= false;
	VisemeWeights m_visemes{};
	WebcamFaceNeutralAverager m_webcamNeutralAverager;
	WebcamBlinkFilter m_blinkFilter;
	FaceProfileRunner m_faceRunner;

	std::shared_ptr<const RetargetChains> m_retargetChains;
	RetargetStage m_retargetStage;
	RetargetResult m_retarget;
	OscStreamer m_oscStreamer;

	TrackingFrameResult m_lastResult;
	bool m_bLastFrameSolved= false;
};
