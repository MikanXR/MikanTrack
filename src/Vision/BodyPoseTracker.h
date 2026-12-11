#pragma once

#include <string>
#include <vector>

#include "opencv2/core/mat.hpp"

#include "BodyPoseTypes.h"
#include "PoseDetector.h"
#include "RtmPoseModel.h"

// Which landmark model the body stage runs
enum class eBodyPoseBackend : int
{
	// RTMPose-m body7: 17 planar keypoints, the lighter model. The metric
	// rig's choice, where depth comes from the stereo wrists.
	RtmPoseBody= 0,
	// RTMW3D-X whole body: 133 keypoints with a root-relative depth per
	// keypoint. The single-camera front-camera mode's choice, where that depth is
	// all the depth there is.
	Rtmw3dWholeBody= 1,
};
const char* bodyPoseBackendToString(eBodyPoseBackend backend);
eBodyPoseBackend bodyPoseBackendFromString(const std::string& name);

struct BodyPoseTrackerConfig
{
	eBodyPoseBackend backend= eBodyPoseBackend::RtmPoseBody;
	// Models run every Nth processed frame
	int frameDivider= 1;
	// Re-run the person detector every Nth MODEL frame no matter how
	// confident the landmark model is. Without this the person box is only
	// ever rebuilt from the previous keypoints, so a drifting or wrongly
	// scaled box feeds itself: measured live, landmark confidence never once
	// fell under its reset gate (minimum 0.52 over 338 model frames) while
	// the geometry was visibly wrong. The hand pipeline carries the same
	// guard for the same reason. While a box is tracked the detector's box
	// is a challenger, not a replacement: the tracked box takes the model
	// frame, and the detector's box is scored on the next divided-out frame
	// and taken over only where its landmarks score higher. On a subject
	// truncated at a desk the detector's box often scores a third of the
	// tracked one's. With a divider of 1 no frame is divided out, so the
	// challenge takes a model frame's one landmark run: the challenger's
	// landmarks are that frame's observation where it wins, and the held
	// observation is re-emitted where it loses. No frame runs the landmark
	// model twice.
	int detectorIntervalFrames= 20;
	// A keypoint below this does not contribute to the tracked box
	float keypointScoreThreshold= 0.3f;
	// The landmark model's file name in the model folder, read at load. Empty
	// takes the backend's own file. A file named here has the backend's
	// output layout.
	std::string landmarkModelFile;
};

// Per-camera body-pose stage: person detection, landmark inference, and the
// detect-vs-track cadence between them. Opt-in per camera, so cameras without
// it pay nothing.
//
// The landmark model is from the RTMPose family, which is TOP-DOWN: this
// class supplies the person box and each keypoint is predicted independently
// with its own score, so joints outside the frame degrade to low confidence
// instead of being invented. BlazePose was tried first and lost decisively
// on this rig - same frames, same session: 99% of frames usable against
// 70%, and 6-8 px of 2D jitter per joint against 53-83 px. It owned its own
// crop (a hip-centered square reaching a "full body" point) which has no
// correct answer for a person truncated at a desk, and it always emitted
// one coherent full-body skeleton, so it fabricated the unseen legs and
// dragged the arms with them.
//
// The person DETECTOR from that family is still here and still useful: only
// its keypoints are read, never its box, which is a face box.
class BodyPoseTracker
{
public:
	// Loads the person detector and the configured landmark model from
	// modelDir. Missing models fail soft: returns false, tracker stays a
	// no-op.
	bool load(const std::string& modelDir, const std::string& preferredEp,
			  const BodyPoseTrackerConfig& config);
	bool isLoaded() const { return m_bLoaded; }
	const char* activeEp() const { return m_landmarkModel.activeEp(); }
	eBodyPoseBackend getBackend() const { return m_config.backend; }

	// The backend is fixed at load; a changed backend here is ignored until
	// the next load
	void setConfig(const BodyPoseTrackerConfig& config);
	const BodyPoseTrackerConfig& getConfig() const { return m_config; }

	void process(const cv::Mat& bgrFrame, BodyPoseObservation& outObservation);

	// Drops box tracking, the held observation, and the frame counter
	void reset();

	// Writes a model result into the 33-slot layout and, for a whole-body
	// result, the face and hand blocks. The observation's validity, box
	// source and model frame index are the caller's.
	static void fillObservation(const RtmPoseResult& result, BodyPoseObservation& outObservation);

private:
	// Person box for this model frame: the tracked one, else the detector's,
	// else the whole frame
	eBodyBoxSource acquireBox(const cv::Mat& bgrFrame, glm::vec2& outBoxMin, glm::vec2& outBoxMax);
	// The detector's person box, clipped to the image. False when it finds
	// no usable person.
	bool detectPersonBox(const cv::Mat& bgrFrame, glm::vec2& outBoxMin, glm::vec2& outBoxMax);
	// The next frame's box from a model result's confident body keypoints.
	// False when too few scored or their extent has collapsed.
	bool makeTrackedBox(const RtmPoseResult& result, glm::vec2& outBoxMin, glm::vec2& outBoxMax) const;
	enum class eChallengeOutcome : int
	{
		// The landmark model did not run: nothing is tracked, or the
		// detector found no person
		NotRun,
		// The challenger scored no higher, and the tracked box stands
		Lost,
		// The challenger scored higher, and its keypoints' box is the
		// tracked one. Its landmarks are in m_challengeResult.
		Won,
	};
	// Scores the detector's box against the tracked one's last result and
	// takes its keypoints' box over when it scores higher
	eChallengeOutcome challengeTrackedBox(const cv::Mat& bgrFrame);

	bool m_bLoaded= false;
	BodyPoseTrackerConfig m_config;

	PoseDetector m_detector;
	RtmPoseModel m_landmarkModel;

	bool m_bBoxTracked= false;
	glm::vec2 m_trackedBoxMin{0.f};
	glm::vec2 m_trackedBoxMax{0.f};

	BodyPoseObservation m_lastObservation;
	int64_t m_frameIndex= 0;
	int64_t m_modelFrameIndex= 0;
	int64_t m_lastDetectModelFrame= -1000;
	// The periodic detect is due and waits for a frame to score its box on
	bool m_bChallengePending= false;

	// Preallocated scratch (steady-state: no per-frame heap churn)
	std::vector<PersonDetection> m_detections;
	RtmPoseResult m_landmarkResult;
	RtmPoseResult m_challengeResult;
};
