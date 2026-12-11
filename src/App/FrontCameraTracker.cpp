#include "FrontCameraTracker.h"

#include "opencv2/core.hpp"

#include "AvatarSkeleton.h"
#include "AvatarTypes.h"
#include "BodyHandHints.h"
#include "BodyPoseSolver.h"
#include "FaceAutoProfile.h"
#include "HandSideMatch.h"
#include "Logger.h"

namespace
{
constexpr const char* k_logLabel= "FrontCameraTracker";
}

bool FrontCameraTracker::startup(const AppConfig& config, const std::string& modelDir,
								 const std::string& wholeBodyModelFile)
{
	m_config= config;
	m_config.frontCamera.enabled= true;
	const int cameraIndex= m_config.frontCamera.cameraIndex;
	if (cameraIndex < 0 || cameraIndex >= (int)m_config.cameraCount() || !frontProfile().intrinsics.present)
	{
		MIKAN_LOG_ERROR(k_logLabel) << "The front camera has no lens";
		return false;
	}

	HandTrackingPipelineConfig pipelineConfig;
	pipelineConfig.flipHandedness= m_config.tracking.flipHandedness;
	pipelineConfig.detectorIntervalFrames= m_config.tracking.detectorIntervalFrames;
	pipelineConfig.freeSlotDetectorIntervalFrames= m_config.tracking.freeSlotDetectorIntervalFrames;
	pipelineConfig.palmScoreThresholdRelaxed= m_config.tracking.palmScoreThresholdRelaxed;
	pipelineConfig.preferredEp= m_config.tracking.onnxEp;
	pipelineConfig.modelDir= modelDir;
	if (!m_pipeline.startup(pipelineConfig))
	{
		MIKAN_LOG_ERROR(k_logLabel) << "The hand models did not load from " << modelDir;
		return false;
	}

	BodyPoseTrackerConfig trackerConfig;
	trackerConfig.backend= eBodyPoseBackend::Rtmw3dWholeBody;
	trackerConfig.frameDivider= frontProfile().bodyPose.poseFrameDivider;
	trackerConfig.detectorIntervalFrames= frontProfile().bodyPose.detectorIntervalFrames;
	trackerConfig.landmarkModelFile= wholeBodyModelFile;
	if (!m_bodyPoseTracker.load(modelDir, m_config.tracking.onnxEp, trackerConfig))
	{
		MIKAN_LOG_ERROR(k_logLabel) << "The body models did not load from " << modelDir;
		return false;
	}

	m_faceRunner.setBinding(makeAutoFaceBinding(nullptr));
	m_blinkFilter.reset(m_config.frontCamera.neutralFacePresent ? &m_config.frontCamera.neutralFace : nullptr);
	applyLens();
	applyRetargetAndStream();
	return true;
}

void FrontCameraTracker::setConfig(const AppConfig& config)
{
	m_config= config;
	m_config.frontCamera.enabled= true;

	HandTrackingPipelineConfig pipelineConfig= m_pipeline.getConfig();
	pipelineConfig.flipHandedness= m_config.tracking.flipHandedness;
	pipelineConfig.detectorIntervalFrames= m_config.tracking.detectorIntervalFrames;
	pipelineConfig.freeSlotDetectorIntervalFrames= m_config.tracking.freeSlotDetectorIntervalFrames;
	pipelineConfig.palmScoreThresholdRelaxed= m_config.tracking.palmScoreThresholdRelaxed;
	m_pipeline.setConfig(pipelineConfig);

	BodyPoseTrackerConfig trackerConfig= m_bodyPoseTracker.getConfig();
	trackerConfig.frameDivider= frontProfile().bodyPose.poseFrameDivider;
	trackerConfig.detectorIntervalFrames= frontProfile().bodyPose.detectorIntervalFrames;
	m_bodyPoseTracker.setConfig(trackerConfig);

	applyLens();
	applyRetargetAndStream();
}

void FrontCameraTracker::applyLens()
{
	const CameraProfile& profile= frontProfile();
	m_landmarkTo3D.configure(profile.intrinsics.intrinsics, m_config.handScale.refLengthMeters);
	m_landmarkTo3D.clearCalibratedSkeleton();
	for (int sideIndex= 0; sideIndex < 2; ++sideIndex)
	{
		if (m_config.handSkeleton.present[sideIndex])
			m_landmarkTo3D.setCalibratedSkeleton((eHandSide)sideIndex, m_config.handSkeleton.skeleton[sideIndex]);
		m_landmarkTo3D.setDepthScale((eHandSide)sideIndex, profile.liftDepthScale[sideIndex]);
	}
}

void FrontCameraTracker::applyRetargetAndStream()
{
	// The stage keeps its holds and filters across a config change and starts
	// over only on a new skeleton
	m_retargetChains= std::make_shared<const RetargetChains>(resolveRetargetChains(m_config, m_avatar.rig));
	m_retargetStage.setConfig(makeRetargetStageConfig(m_config, m_avatar.rig, *m_retargetChains, m_avatar.skeleton));

	const BodyDimensions bodyDimensions= makeBodyDimensions(m_config);
	OscStreamerConfig oscConfig;
	oscConfig.enabled= true;
	oscConfig.maxRateHz= 0.f;
	oscConfig.forearmLengthMeters= bodyDimensions.forearmLengthMeters;
	oscConfig.upperArmLengthMeters= bodyDimensions.upperArmLengthMeters;
	oscConfig.shoulderWidthMeters= bodyDimensions.shoulderWidthMeters;
	oscConfig.vmcHeadOffsetMeters= m_config.osc.vmcHeadOffsetMeters;
	oscConfig.avatarSkeleton= m_avatar.skeleton;
	oscConfig.avatarPath= m_avatar.path;
	oscConfig.avatarTitle= m_avatar.title;
	oscConfig.avatarSha256= m_avatar.sha256;
	oscConfig.faceBinding= m_faceRunner.getBinding();
	m_oscStreamer.setConfig(oscConfig);
}

void FrontCameraTracker::setAvatar(const FrontCameraTrackerAvatar& avatar)
{
	m_avatar= avatar;
	// The evaluator state carries over to the new binding by call site
	m_faceRunner.setBinding(makeAutoFaceBinding(m_avatar.model.get()));
	applyRetargetAndStream();
}

void FrontCameraTracker::setVisemes(const VisemeWeights* weights)
{
	m_bVisemesPresent= weights != nullptr;
	if (weights != nullptr)
		m_visemes= *weights;
}

void FrontCameraTracker::seedBodyHandHints()
{
	if (m_hintCooldownFrames > 0)
	{
		m_hintCooldownFrames--;
		return;
	}

	// The last frame's observation: the hand pipeline runs ahead of the body
	// tracker on each frame, so the hands a hint names are a frame old
	std::vector<HandSearchHint> hints;
	std::vector<HandBox> handBoxes;
	makeBodyHandHints(m_lastResult.body, m_lastResult.frameWidth, m_lastResult.frameHeight, hints, handBoxes);
	if (!hints.empty())
	{
		m_pipeline.setSearchHints(hints, handBoxes);
		m_hintCooldownFrames= 2; // retry every ~3 frames while unseen
	}
}

void FrontCameraTracker::processFrame(const cv::Mat& bgrFrame, double timestampMs,
									  std::vector<std::vector<uint8_t>>& outPackets)
{
	outPackets.clear();
	if (bgrFrame.empty())
		return;

	TrackingFrameResult result;
	result.frameIndex= m_frameIndex++;
	result.timestampMs= timestampMs;
	result.frameWidth= bgrFrame.cols;
	result.frameHeight= bgrFrame.rows;

	// The camera's stages, in the order a front camera's frame takes them
	seedBodyHandHints();
	m_pipeline.process(bgrFrame, result);
	m_bodyPoseTracker.process(bgrFrame, result.body);
	// The body model labels a hand by the arm it ends, so its hands name each
	// slot's side before the lift sees the hand
	applyHandSideCorrection(result);
	m_landmarkTo3D.process(result);
	finishFrame(result, true, outPackets);
}

void FrontCameraTracker::processWithoutFrame(double timestampMs, std::vector<std::vector<uint8_t>>& outPackets)
{
	outPackets.clear();

	// A frame nobody is in: the camera's stages are skipped and the rest run
	TrackingFrameResult result;
	result.frameIndex= m_frameIndex++;
	result.timestampMs= timestampMs;
	finishFrame(result, false, outPackets);
}

void FrontCameraTracker::finishFrame(TrackingFrameResult& result, bool bHasFrame,
									 std::vector<std::vector<uint8_t>>& outPackets)
{
	const double timestampMs= result.timestampMs;

	// The face: the mouth, the webcam source and the Blink stage side by
	// side, then the profile over them
	const FrontCameraConfig& frontCamera= m_config.frontCamera;
	const WholeBodyFaceRatios* neutralFace= frontCamera.neutralFacePresent ? &frontCamera.neutralFace : nullptr;
	FaceSources::Viseme& viseme= result.face.viseme;
	viseme= FaceSources::Viseme();
	if (m_bVisemesPresent)
	{
		viseme.present= true;
		viseme.weights= m_visemes;
	}
	fillWebcamFaceSource(result.body, true, neutralFace, result.face.webcam);
	m_webcamNeutralAverager.add(result.body, timestampMs);
	if (!m_blinkFilter.isSeededFrom(neutralFace))
		m_blinkFilter.reset(neutralFace);
	m_blinkFilter.update(result.body, true, timestampMs, m_config.blink, result.face.blink);
	m_faceRunner.evaluate(result.face, timestampMs);

	// The retarget: the front-camera pipeline, and the position pipeline on
	// a frame it cannot solve
	m_bLastFrameSolved= false;
	if (bHasFrame && m_avatar.skeleton != nullptr)
	{
		const MikanMatrix3d& cameraMatrix= frontProfile().intrinsics.intrinsics.undistorted_camera_matrix;
		FrontCameraModel cameraModel;
		cameraModel.fx= (float)cameraMatrix.x0;
		cameraModel.fy= (float)cameraMatrix.y1;
		cameraModel.cx= (float)cameraMatrix.z0;
		cameraModel.cy= (float)cameraMatrix.z1;
		cameraModel.width= result.frameWidth;
		cameraModel.height= result.frameHeight;
		m_bLastFrameSolved=
			m_retargetStage.solveFrontCamera(result, cameraModel, result.head, timestampMs, m_retarget);
	}
	if (!m_bLastFrameSolved)
		m_retargetStage.solvePosition(result, m_retarget);

	m_oscStreamer.encodeFrame(result, m_retarget, outPackets);
	m_lastResult= result;
}

bool FrontCameraTracker::captureNeutral()
{
	FrontCameraNeutralPose neutral;
	if (!m_retargetStage.captureNeutral(neutral))
	{
		MIKAN_LOG_WARNING(k_logLabel) << "Neutral capture skipped: no torso solved yet";
		return false;
	}
	// The face's rest, when the camera saw it over the last frames
	neutral.facePresent= m_webcamNeutralAverager.average(m_lastResult.timestampMs, neutral.face);

	FrontCameraConfig& frontCamera= m_config.frontCamera;
	frontCamera.neutralPresent= neutral.present;
	frontCamera.neutralTorso= neutral.torso;
	frontCamera.neutralShoulderMidpoint= neutral.shoulderMidpoint;
	frontCamera.neutralHead= neutral.head;
	frontCamera.neutralFacePresent= neutral.facePresent;
	frontCamera.neutralFace= neutral.face;
	applyRetargetAndStream();
	return true;
}
