#include "TestCommon.h"

#include "BodyPoseTracker.h"
#include "FrameRecorder.h"

// Re-runs the body-pose stage over the RAW FRAMES stored beside a recording,
// so "which pose model is better on my rig" is a measurement rather than an
// impression. The landmark recording alone cannot answer it: it replays every
// stage after inference, but the model's input is gone.
//
// Frames are only present when raw frame recording was turned on for that
// session (opt-in, off by default).
//
// usage: --replay-bodypose <recording.jsonl> [camera] [rtmpose|rtmw3d] [divider=<n>] [ep=gpu|cpu]
//
// The camera defaults to the first one the recorded project's mode runs body
// pose on (a front-camera take's front camera). The backend defaults to the one
// the take's body observations name on it; naming the other
// re-runs the same frames through it, the model A/B. divider runs the
// models every nth frame as the live stage does, for a take that stored
// every frame: the tracker's cadence between model and held frames is then
// the live one, and the report counts the model frames the person was lost
// on.

namespace
{
// A body observation whose mean keypoint score is under this has lost the
// person: a tracked crop on a seated user scores about 0.5
constexpr float kLostConfidence= 0.3f;
struct JointStats
{
	const char* name;
	ePoseLandmark landmark;
	std::vector<float> scores;
	std::vector<float> steps; // px between consecutive model results
	glm::vec2 lastPoint{0.f};
	bool bHaveLast= false;
	// Whole-body backend only: hip-relative depth, m, and its step between
	// consecutive model results
	std::vector<float> depths;
	std::vector<float> depthSteps;
	float lastDepth= 0.f;
	bool bHaveLastDepth= false;
};

float median(std::vector<float>& values)
{
	if (values.empty())
		return 0.f;
	std::sort(values.begin(), values.end());
	return values[values.size() / 2];
}

float percentile(std::vector<float>& values, float fraction)
{
	if (values.empty())
		return 0.f;
	std::sort(values.begin(), values.end());
	return values[std::min((size_t)(values.size() * fraction), values.size() - 1)];
}
} // namespace

static int runReplayBodyPose(const TestArgs& args)
{
	if (args.empty())
	{
		MIKAN_LOG_ERROR("replay-bodypose")
			<< "usage: --replay-bodypose <recording.jsonl> [cameraIndex] [rtmpose|rtmw3d] [divider=<n>] [ep=gpu|cpu]";
		return 1;
	}

	const std::string recordingPath= args[0];
	int requestedCamera= -1;
	std::string requestedBackend;
	int frameDivider= 1;
	std::string preferredEp= "gpu";
	for (size_t i= 1; i < args.size(); ++i)
	{
		if (args[i] == "rtmpose" || args[i] == "rtmw3d")
			requestedBackend= args[i];
		else if (args[i].rfind("ep=", 0) == 0)
			preferredEp= args[i].substr(3);
		else if (args[i].rfind("divider=", 0) == 0)
			frameDivider= std::max(atoi(args[i].c_str() + 8), 1);
		else
			requestedCamera= atoi(args[i].c_str());
	}

	TrackingReplay replay;
	std::string error;
	if (!replay.load(recordingPath, error))
	{
		MIKAN_LOG_ERROR("replay-bodypose") << "Load failed: " << error;
		return 1;
	}

	const std::string frameDirectory= TrackingRecording::makeFrameDirectoryPath(recordingPath);
	if (!std::filesystem::exists(frameDirectory))
	{
		MIKAN_LOG_ERROR("replay-bodypose")
			<< "No frames beside this recording (" << frameDirectory
			<< "). Enable 'Also record raw camera frames' in the Timeline panel and record again.";
		return 1;
	}

	// Default to the first camera the recorded project's mode runs body pose on
	int cameraIndex= requestedCamera;
	for (int i= 0; cameraIndex < 0 && i < (int)replay.getRecordedConfig().cameraCount(); ++i)
	{
		if (getBodyPoseBackend(replay.getRecordedConfig(), i).has_value())
			cameraIndex= i;
	}
	if (cameraIndex < 0 || cameraIndex >= (int)replay.getRecordedConfig().cameraCount())
	{
		MIKAN_LOG_ERROR("replay-bodypose") << "No camera ran body pose; pass a camera index";
		return 1;
	}

	BodyPoseTrackerConfig trackerConfig;
	// Every stored frame runs the models unless a divider is given
	trackerConfig.frameDivider= frameDivider;
	trackerConfig.detectorIntervalFrames=
		replay.getRecordedConfig().camera(cameraIndex).bodyPose.detectorIntervalFrames;
	// An explicit backend wins. Otherwise the model the take's own body
	// observations name on the camera, the body model where they name none.
	if (!requestedBackend.empty())
	{
		trackerConfig.backend= bodyPoseBackendFromString(requestedBackend);
	}
	else
	{
		const std::optional<eBodyPoseBackend> recordedBackend=
			replay.findRecordedBodyPoseBackends()[cameraIndex];
		trackerConfig.backend= recordedBackend.value_or(eBodyPoseBackend::RtmPoseBody);
	}

	BodyPoseTracker tracker;
	if (!tracker.load("models", preferredEp, trackerConfig))
	{
		MIKAN_LOG_ERROR("replay-bodypose") << "Failed to load the body pose models";
		return 1;
	}

	MIKAN_LOG_INFO("replay-bodypose")
		<< "backend " << bodyPoseBackendToString(tracker.getBackend()) << ", ep=" << tracker.activeEp()
		<< ", camera " << cameraIndex << ", frames from " << frameDirectory;

	std::vector<JointStats> joints= {
		{"shoulderL", ePoseLandmark::LEFT_SHOULDER}, {"shoulderR", ePoseLandmark::RIGHT_SHOULDER},
		{"elbowL", ePoseLandmark::LEFT_ELBOW},       {"elbowR", ePoseLandmark::RIGHT_ELBOW},
		{"wristL", ePoseLandmark::LEFT_WRIST},       {"wristR", ePoseLandmark::RIGHT_WRIST},
		{"nose", ePoseLandmark::NOSE},
	};

	int framesFound= 0;
	int framesMissing= 0;
	int observationsValid= 0;
	int boxSourceCounts[4]= {0, 0, 0, 0};
	int64_t lastModelFrameIndex= -1;
	int modelFrames= 0;
	int lostModelFrames= 0;
	int lostRun= 0;
	int longestLostRun= 0;
	std::vector<float> inferenceMs;

	for (int frameIndex= 0; frameIndex < replay.getFrameCount(); ++frameIndex)
	{
		const RecordedFrame& recorded= *replay.getFrame(frameIndex).recorded;
		for (const RecordedCameraInput& fresh : recorded.freshCameras)
		{
			if (fresh.cameraIndex != cameraIndex)
				continue;

			const std::string framePath=
				FrameRecorder::makeFramePath(frameDirectory, cameraIndex, fresh.frameIndex);
			const cv::Mat image= cv::imread(framePath, cv::IMREAD_COLOR);
			if (image.empty())
			{
				framesMissing++;
				continue;
			}
			framesFound++;

			BodyPoseObservation observation;
			const auto start= std::chrono::steady_clock::now();
			tracker.process(image, observation);
			inferenceMs.push_back(
				(float)std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start)
					.count());

			// A held frame repeats the last model result and adds nothing
			if (observation.valid && observation.modelFrameIndex == lastModelFrameIndex)
				continue;
			lastModelFrameIndex= observation.modelFrameIndex;
			modelFrames++;
			// The person is lost where the body's mean score is under the bar
			if (!observation.valid || observation.confidence < kLostConfidence)
			{
				lostModelFrames++;
				lostRun++;
				longestLostRun= std::max(longestLostRun, lostRun);
			}
			else
			{
				lostRun= 0;
			}

			boxSourceCounts[(int)observation.boxSource]++;
			if (!observation.valid)
				continue;
			observationsValid++;

			for (JointStats& joint : joints)
			{
				const int index= (int)joint.landmark;
				if (!observation.isProvided(index))
					continue;
				joint.scores.push_back(observation.visibility[index]);

				const glm::vec2 point(observation.imagePoints[index]);
				if (joint.bHaveLast)
					joint.steps.push_back(glm::length(point - joint.lastPoint));
				joint.lastPoint= point;
				joint.bHaveLast= true;

				if (observation.hasDepth)
				{
					const float depth= observation.imagePoints[index].z;
					joint.depths.push_back(depth);
					if (joint.bHaveLastDepth)
						joint.depthSteps.push_back(std::fabs(depth - joint.lastDepth));
					joint.lastDepth= depth;
					joint.bHaveLastDepth= true;
				}
			}
		}
	}

	if (framesFound == 0)
	{
		MIKAN_LOG_ERROR("replay-bodypose") << "No frames matched camera " << cameraIndex;
		return 1;
	}

	MIKAN_LOG_INFO("replay-bodypose")
		<< "frames " << framesFound << " (missing " << framesMissing << "), observation valid on "
		<< observationsValid << " (" << (100 * observationsValid / std::max(framesFound, 1)) << "%)";
	MIKAN_LOG_INFO("replay-bodypose")
		<< "box source: detector " << boxSourceCounts[(int)eBodyBoxSource::Detector] << ", tracked "
		<< boxSourceCounts[(int)eBodyBoxSource::Tracked] << ", full frame "
		<< boxSourceCounts[(int)eBodyBoxSource::FullFrame] << ", none "
		<< boxSourceCounts[(int)eBodyBoxSource::None];
	MIKAN_LOG_INFO("replay-bodypose") << "model frames " << modelFrames << ", person lost (body score under "
									  << kLostConfidence << ") on " << lostModelFrames << ", longest run "
									  << longestLostRun;
	MIKAN_LOG_INFO("replay-bodypose") << "stage time per frame: median " << median(inferenceMs) << " ms, longest "
									  << (inferenceMs.empty() ? 0.f : *std::max_element(inferenceMs.begin(), inferenceMs.end()))
									  << " ms";

	MIKAN_LOG_INFO("replay-bodypose") << "per-joint score and 2D step between model results:";
	for (JointStats& joint : joints)
	{
		if (joint.scores.empty())
		{
			MIKAN_LOG_INFO("replay-bodypose") << "  " << joint.name << ": not emitted by the model";
			continue;
		}
		const float scoreMedian= median(joint.scores);
		const int aboveGate= (int)std::count_if(joint.scores.begin(), joint.scores.end(),
												[](float s) { return s >= 0.5f; });
		MIKAN_LOG_INFO("replay-bodypose")
			<< "  " << joint.name << ": score med " << scoreMedian << ", >=0.5 on "
			<< (100 * aboveGate / (int)joint.scores.size()) << "%, step med " << median(joint.steps)
			<< " px p90 " << percentile(joint.steps, 0.9f) << " px";
		if (!joint.depths.empty())
		{
			MIKAN_LOG_INFO("replay-bodypose")
				<< "    hip-relative depth med " << median(joint.depths) << " m, depth step med "
				<< median(joint.depthSteps) * 100.f << " cm p90 " << percentile(joint.depthSteps, 0.9f) * 100.f
				<< " cm";
		}
	}

	return 0;
}

MIKAN_REGISTER_TEST("--replay-bodypose", "Re-run body pose over a recording's raw frames",
					eTestCategory::Tool, runReplayBodyPose);
