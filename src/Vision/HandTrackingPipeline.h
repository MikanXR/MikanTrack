#pragma once

#include <array>
#include <memory>
#include <string>
#include <vector>

#include "opencv2/core/mat.hpp"

#include "HandLandmarkModel.h"
#include "PalmDetector.h"
#include "TrackingTypes.h"

struct HandTrackingPipelineConfig
{
	// "gpu" | "cpu" (session recreation requires a pipeline restart, so
	// setConfig ignores changes to this and modelDir)
	std::string preferredEp= "gpu";
	// model directory relative to the working directory (exe dir)
	std::string modelDir= "models";

	// MediaPipe's handedness classifier assumes a mirrored/selfie view; with
	// an unmirrored (rear/webcam) feed the label must be flipped
	bool flipHandedness= true;

	// run the palm detector at least every N frames even with 2 active slots
	// (drift guard)
	int detectorIntervalFrames= 30;
	// with a slot free the palm detector runs every N frames. 1 is every
	// frame. A camera whose body model seeds the hands can wait longer.
	int freeSlotDetectorIntervalFrames= 1;

	float palmScoreThreshold= 0.5f;     // mp_palmdet.py default
	// Relaxed detection cutoff used while REACQUIRING: a slot is free AND a
	// slot was lost within relaxedDetectorWindowFrames. Recall when a known
	// hand vanished, precision otherwise - safe because the fusion gates
	// (clustering, residual veto, temporal/spatial priors) catch the extra
	// false positives a lower cutoff lets through.
	float palmScoreThresholdRelaxed= 0.25f;
	int relaxedDetectorWindowFrames= 90; // ~1.5s at 60fps
	float palmNmsIouThreshold= 0.3f;    // mp_palmdet.py default
	float handPresenceThreshold= 0.5f;  // slot keepalive threshold
	int handPresenceLostFrames= 2;      // consecutive low-presence frames before slot deactivates
	float slotDedupeIouThreshold= 0.3f; // palm detection vs active slot IoU
	int handednessSwitchFrames= 15;     // consecutive contradictions before a slot flips side

	// A tracked slot's read that names the other hand with its knuckles wound
	// the other way round is the hand model's mirror of the hand. It is not
	// published, does not become the next crop and does not count toward the
	// slot's side. After this many in a row the read is kept instead, so a
	// slot that began on a mirrored read is not shut out for good.
	bool dropMirroredReads= true;
	int mirroredReadMaxRunFrames= 30;

	// Duplicate-slot guard: after a clap/overlap both slots can end up
	// tracking the SAME physical hand (their landmark ROIs converge), which
	// blocks the free slot the separated hand needs. Sustained near-identical
	// hand boxes -> kill the lower-presence slot.
	float slotDuplicateIouThreshold= 0.6f;
	int slotDuplicateKillFrames= 6;
};

// Search hint: where a hand this camera lost should be, seeding a direct
// landmark-model attempt (no palm detection needed). Two sources. A
// cross-camera hint is another camera's tracked hand, its fused world pose
// projected into this camera's image. A body hint is the whole-body model's
// own hand on this camera, for a camera with no extrinsics to project through.
struct HandSearchHint
{
	glm::vec2 centerPx{0.f};   // palm center
	glm::vec2 dirPx{0.f, -1.f}; // wrist->fingers direction (unit)
	float palmSizePx= 0.f;     // wrist->middle-MCP distance

	// From the body model. A body hint may evict a slot when none is free
	// (chooseSlotToEvict).
	bool bFromBody= false;
	// The palm keypoints the landmark crop is built from, when the source has
	// the hand's own landmarks. Without them the crop's keypoints are
	// synthesized around the center.
	bool bHasPalmKeypoints= false;
	std::array<glm::vec2, 7> palmKeypoints{};
};

// One camera's landmark ROI box, for the seed redundancy test
struct HandBox
{
	glm::vec2 min{0.f};
	glm::vec2 max{0.f};
};

// The places the hand model has turned body seeds down. With a hand out of
// view the body model still places it, at the frame's edge where the arm
// leaves, and scores it as a hand. The hand model says no, and asking again
// every few frames gets the same answer. So a place it turned down is closed
// to body hints for a few frames, and for twice as long each time it turns
// the same place down again, up to a cap. One refusal of a real hand, a
// blurred frame, costs the short first wait. A place is the turned-down
// seed's box as HandTrackingPipeline::isSeedRedundant measures it, so a hint
// outside it is a hand that moved and is seeded at once.
class BodySeedBackoff
{
public:
	static constexpr int k_firstFrames= 3;
	static constexpr int k_maxFrames= 60;
	// A place not turned down again for this long after it reopens is forgotten
	static constexpr int k_memoryFrames= 60;

	// Once per frame
	void tick();
	bool isClosed(const glm::vec2& centerPx) const;
	void noteRejected(const HandBox& seedBox);
	// The hand model kept a seed here: the place is a hand's
	void noteAccepted(const HandBox& seedBox);
	void clear() { m_places.clear(); }

private:
	struct Place
	{
		HandBox box;
		int closedFrames= 0;
		int forgetFrames= 0;
		int refusals= 0;
	};
	std::vector<Place> m_places;
};

// Where the body model's hints go, the same funnel the cross-camera hints
// have below, with the evictions a body hint alone can make
struct HandBodySeedStats
{
	int offered= 0;
	int skippedTooSmall= 0;
	int skippedRedundant= 0;
	int skippedBackoff= 0;    // on a place the hand model turned a body seed down within the backoff
	int skippedNoFreeSlot= 0; // no free slot and no slot off both whole-body hands
	int applied= 0;           // a slot was seeded, an evicted one included
	int evicted= 0;           // a slot on neither whole-body hand gave way to the hint
	int rejectedByModel= 0;
	int accepted= 0;
};

// Where cross-camera seeds go, cumulative since startup. Seeding runs UPSTREAM
// of the tracking recording (recordings capture post-model results), so it
// cannot be replayed offline and a counter is the only way to see which gate
// is consuming the hints. The body model's hints are counted apart in body.
struct HandSeedStats
{
	HandBodySeedStats body;
	int candidates= 0;        // fused hands the vision thread tried to seed here
	int skippedProjection= 0; // behind the camera or outside the image
	int offered= 0;           // hints handed to the pipeline
	int skippedTooSmall= 0;   // projected palm too small to crop around
	int skippedRedundant= 0;  // landed on a hand this camera already tracks
	int skippedNoFreeSlot= 0;
	int applied= 0;           // a slot was seeded
	int rejectedByModel= 0;   // first landmark pass found no confident hand
	int accepted= 0;          // survived that pass and became a tracked hand
};

// Orchestrates the MediaPipe-style tracking graph on the inference thread:
//   - two hand slots with landmark-driven ROI reuse (palm detector only runs
//     when a slot is free or every detectorIntervalFrames as a drift guard)
//   - handedness resolution with temporal stickiness
// Fills the image-space fields of TrackingFrameResult; camera/world space and
// the parametric hand poses are filled later by the Tracking module
// (LandmarkTo3D / SpaceTransforms). Body pose (elbows/shoulders/head) is a
// separate opt-in per-camera stage (BodyPoseTracker), not part of this graph.
//
// THREAD AFFINITY: startup/process/shutdown must all happen on the same
// (inference) thread — the ONNX sessions live on it.
class HandTrackingPipeline
{
public:
	HandTrackingPipeline()= default;

	// Loads the palm detection + hand landmark models
	bool startup(const HandTrackingPipelineConfig& config);

	HandTrackingPipelineConfig getConfig() const { return m_config; }
	void setConfig(const HandTrackingPipelineConfig& config);

	// "DirectML" | "CUDA" | "CPU" | "none"
	const char* getActiveExecutionProvider() const;

	// Runs one frame; fills hands/arms image-space fields, debug detection
	// boxes and inferenceMs on outResult
	void process(const cv::Mat& bgrFrame, TrackingFrameResult& outResult);

	// Which of two contending slots claims its preferred side first (0 = A,
	// 1 = B). The loser is displaced to the free side, so this decides the
	// published L/R labels whenever both slots want the same side. Exposed
	// for the --test-fusion self test.
	static int preferredSlotOrder(float rightProbA, float presenceA, float rightProbB, float presenceB);

	// True when a read is the mirror of the hand its slot tracks: the read
	// alone names the other hand, and the index and pinky knuckles lie on
	// swapped sides of the wrist against the slot's last kept landmarks. A
	// hand turning over changes the winding and keeps its name, and a slot
	// labelled the wrong side changes neither from one read to the next.
	static bool isMirroredRead(const std::array<glm::vec3, HAND_LANDMARK_COUNT>& keptImagePoints,
							   const std::array<glm::vec3, HAND_LANDMARK_COUNT>& readImagePoints,
							   eHandSide slotSide, float readRightProb);

	// Reads dropped as mirrored since startup
	int getMirroredReadsDropped() const { return m_mirroredReadsDropped; }

	// Queues search hints for the next process() call, replacing any queued
	// (same thread as process; hints landing on an already-tracked hand are
	// ignored). bodyHandBoxes: with body hints, the boxes of both whole-body
	// hands, which a slot has to be off to be evicted.
	void setSearchHints(const std::vector<HandSearchHint>& hints, const std::vector<HandBox>& bodyHandBoxes= {})
	{
		m_searchHints= hints;
		m_bodyHandBoxes= bodyHandBoxes;
		for (const HandSearchHint& hint : hints)
		{
			if (hint.bFromBody)
				m_seedStats.body.offered++;
			else
				m_seedStats.offered++;
		}
	}

	// The palm detection a hint seeds its slot with: the hint's own palm
	// keypoints when it carries them, else keypoints synthesized around its
	// center. Exposed for the --test-seeding self test.
	static PalmDetection makeSeedDetection(const HandSearchHint& hint);

	// The slot a body hint takes when none is free: one whose box touches
	// neither whole-body hand's box (each inflated about its centre, as
	// isSeedRedundant inflates), the lower presence of two. -1 when every
	// slot is on a whole-body hand, or when there is no whole-body hand to
	// judge by. POSITIONAL like the redundancy test: the body model places a
	// hand by the whole figure, so a slot nowhere near either hand is the palm
	// detector on something hand-shaped in the scene. Exposed for the
	// --test-seeding self test.
	static int chooseSlotToEvict(const std::array<HandBox, 2>& slotBoxes, const std::array<float, 2>& slotPresences,
								 const std::vector<HandBox>& bodyHandBoxes);

	// Whether a hint duplicates a hand this camera already tracks. POSITIONAL
	// on purpose: a camera can track the right physical hand under the wrong
	// side label, which is exactly what happens after a hand leaves and
	// re-enters, so a label comparison would both miss real duplicates and
	// suppress real seeds. Boxes are inflated about their centre first, since
	// the projected centre carries the OTHER camera's depth error - a range
	// error along its view ray arrives here as a lateral offset.
	// Exposed for the --test-seeding self test.
	static bool isSeedRedundant(const glm::vec2& centerPx, const std::vector<HandBox>& activeBoxes);

	// Cross-camera seeding accounting. The vision thread owns the two counters
	// that describe hints it never handed over; everything after that is
	// counted here, so consumers read one struct.
	const HandSeedStats& getSeedStats() const { return m_seedStats; }
	void noteSeedCandidate(bool bProjectedIntoFrame)
	{
		m_seedStats.candidates++;
		if (!bProjectedIntoFrame)
			m_seedStats.skippedProjection++;
	}

private:
	struct HandSlot
	{
		bool active= false;
		// a palm detection is pending until the first landmark pass consumes
		// it, and a pass that finds no confident hand drops the slot
		bool hasPendingDetection= false;
		// pending detection came from a search hint, counted in the seed funnel
		bool bSeededFromHint= false;
		// and that hint was the body model's
		bool bSeededFromBody= false;
		PalmDetection pendingDetection;

		std::array<glm::vec3, HAND_LANDMARK_COUNT> imagePoints{};
		std::array<glm::vec3, HAND_LANDMARK_COUNT> modelPoints{};
		glm::vec2 roiBoxMin{0.f}; // hand box used for detection dedupe + ROI seed
		glm::vec2 roiBoxMax{0.f};
		DetectionBox lastRoiDebug;

		float presence= 0.f;
		float handednessScore= 0.5f; // smoothed raw model score
		float rightProb= 0.5f;       // flip-adjusted P(right hand)
		int lowPresenceFrames= 0;
		int framesSinceDetection= 0;

		bool sideInitialized= false;
		eHandSide side= eHandSide::Left;
		int sideContradictionFrames= 0;

		// this frame's read was the hand's mirror: the landmarks are the last
		// kept ones and the slot is not published
		bool bReadDropped= false;
		int droppedReadRun= 0;

		void deactivate()
		{
			active= false;
			bReadDropped= false;
			droppedReadRun= 0;
			hasPendingDetection= false;
			bSeededFromHint= false;
			bSeededFromBody= false;
			presence= 0.f;
			handednessScore= 0.5f;
			rightProb= 0.5f;
			lowPresenceFrames= 0;
			framesSinceDetection= 0;
			sideInitialized= false;
			sideContradictionFrames= 0;
		}
	};

	void runPalmDetectionStage(const cv::Mat& bgrFrame, TrackingFrameResult& outResult);
	void applySearchHints();
	void runHandLandmarkStage(const cv::Mat& bgrFrame);
	void killDuplicateSlots();
	void resolveHandedness(int frameWidth);
	void publishHands(TrackingFrameResult& outResult);

	int countActiveSlots() const;

	HandTrackingPipelineConfig m_config;

	PalmDetector m_palmDetector;
	HandLandmarkModel m_handLandmarkModel;

	std::array<HandSlot, 2> m_slots;
	int m_mirroredReadsDropped= 0;

	int64_t m_frameIndex= -1;
	int m_framesSinceDetector= 0;
	int m_duplicateOverlapFrames= 0;

	// Reacquisition window bookkeeping: when the active slot count drops, the
	// palm detector runs with the relaxed score threshold for a short window
	int m_lastActiveSlotCount= 0;
	int64_t m_lastSlotLossFrame= -1;

	std::vector<HandSearchHint> m_searchHints;
	// Both whole-body hands' boxes, set with the body hints they came with
	std::vector<HandBox> m_bodyHandBoxes;
	// The places closed to body hints for now
	BodySeedBackoff m_bodySeedBackoff;
	HandSeedStats m_seedStats;
	// scratch for isSeedRedundant, so the per-frame path allocates nothing
	std::vector<HandBox> m_activeBoxes;

	// scratch
	std::vector<PalmDetection> m_palmDetections;
	HandLandmarkResult m_handResult;
};
