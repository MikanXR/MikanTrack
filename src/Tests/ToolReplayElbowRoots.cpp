#include "TestCommon.h"

#include "ForearmReachWatch.h"

// The elbow root instrument: replays each recording with the IMU overlay off,
// so the body solver fills both forearms from the camera, and reports per arm
// what the solver's root choice did. A wrong root shows as wrist bends no wrist
// makes, a forearm length too short for the landmarks as a reach shortfall,
// and a switch as a root the wrist bend took back. On a take that carries
// recorded IMU forearms the solver's forearm is measured against them, overall
// and on either side of each switch, which is what says whether a switch went
// toward the truth.

namespace
{
	// A wrist bend past this reads as a wrong root in the report. The solver
	// keeps its own limit; this one only sorts the frames.
	constexpr float k_reportBendDegrees= 75.f;
	constexpr float k_reportStepMeters= 0.10f;
	// Model frames compared on each side of a switch
	constexpr int k_switchWindowFrames= 30;
	// Model frames the published forearm takes to ease onto a new root
	constexpr int k_switchSettleFrames= 8;

	struct ArmSample
	{
		int frameIndex= 0;
		glm::vec3 elbowWorld{0.f};
		float wristBendDegrees= 0.f;
		float shortfallMeters= 0.f;
		float handConfidence= 0.f;
		// The elbow's height over the shoulder, meters. A parked elbow sits
		// near zero where a hanging one is a forearm or more below.
		bool bHasShoulder= false;
		float elbowAboveShoulderMeters= 0.f;
		bool bRootSwitched= false;
		bool bHasImuAngle= false;
		float imuAngleDegrees= 0.f;
	};

	float percentile(std::vector<float> values, float fraction)
	{
		if (values.empty())
			return 0.f;
		std::sort(values.begin(), values.end());
		const size_t index= std::min((size_t)(fraction * (float)(values.size() - 1) + 0.5f), values.size() - 1);
		return values[index];
	}

	// The body observation the solver reads: the valid one with the best score
	int64_t findModelFrameIndex(const TrackingReplay::ReplayFrame& frame)
	{
		int64_t modelFrameIndex= -1;
		float bestConfidence= -1.f;
		for (size_t cameraIndex= 0; cameraIndex < frame.perCamera.size(); ++cameraIndex)
		{
			if (!frame.perCameraValid[cameraIndex])
				continue;
			const BodyPoseObservation& body= frame.perCamera[cameraIndex].body;
			if (body.valid && body.confidence > bestConfidence)
			{
				bestConfidence= body.confidence;
				modelFrameIndex= body.modelFrameIndex;
			}
		}
		return modelFrameIndex;
	}

	float meanImuAngle(const std::vector<ArmSample>& samples, int first, int last, int& outCount)
	{
		float sum= 0.f;
		outCount= 0;
		for (int index= std::max(first, 0); index <= last && index < (int)samples.size(); ++index)
		{
			if (!samples[index].bHasImuAngle)
				continue;
			sum+= samples[index].imuAngleDegrees;
			outCount++;
		}
		return outCount > 0 ? sum / (float)outCount : 0.f;
	}
}

static int runReplayElbowRootsTool(const TestArgs& args)
{
	if (args.empty())
	{
		MIKAN_LOG_ERROR("replay-elbow-roots") << "usage: --replay-elbow-roots <recording.jsonl>...";
		return 1;
	}

	int failedLoads= 0;
	for (const std::string& recordingPath : args)
	{
		TrackingReplay replay;
		std::string error;
		if (!replay.load(recordingPath, error))
		{
			MIKAN_LOG_ERROR("replay-elbow-roots") << "Load failed: " << recordingPath << ": " << error;
			failedLoads++;
			continue;
		}
		replay.runAll();

		// The cameras-only pass: every forearm is the body solver's
		TrackingReplay::WhatIfParams params= replay.makeDefaultWhatIfParams();
		params.bApplyRecordedImu= false;
		replay.runWhatIf(params);

		const BodyConfig& body= replay.getRecordedConfig().body;
		const float forearmLength= body.forearmLengthMeters;
		MIKAN_LOG_INFO("replay-elbow-roots")
			<< recordingPath << ": " << replay.getFrameCount() << " frames, shoulder width "
			<< body.shoulderWidthMeters << " m, forearm " << forearmLength << " m";

		std::array<std::vector<ArmSample>, 2> samples;
		ForearmReachWatch reachWatch;
		int warningFrames= 0;
		float warningNeedsMeters= 0.f;
		int modelFrames= 0;
		int64_t lastModelFrameIndex= -1;
		for (int frameIndex= 0; frameIndex < replay.getFrameCount(); ++frameIndex)
		{
			const TrackingReplay::ReplayFrame& frame= replay.getFrame(frameIndex);
			if (frame.bHasWhatIf)
			{
				const float needed= reachWatch.update(frame.whatIfFused, forearmLength);
				if (needed > 0.f)
				{
					warningFrames++;
					warningNeedsMeters= std::max(warningNeedsMeters, needed);
				}
			}
			const int64_t modelFrameIndex= findModelFrameIndex(frame);
			if (modelFrameIndex < 0 || modelFrameIndex == lastModelFrameIndex || !frame.bHasWhatIf)
				continue;
			lastModelFrameIndex= modelFrameIndex;
			modelFrames++;

			for (int sideIndex= 0; sideIndex < 2; ++sideIndex)
			{
				const HandPose& pose= frame.whatIfFused.poses[sideIndex];
				if (!pose.hasForearmPose || !pose.hasWorldPose)
					continue;

				const TrackingFrameResult::ArmSolveDiagnostics& armSolve= frame.whatIfFused.armSolve[sideIndex];
				ArmSample sample;
				sample.frameIndex= frameIndex;
				sample.elbowWorld= pose.getElbowPositionWorld(forearmLength);
				sample.wristBendDegrees= armSolve.wristBendDegrees;
				sample.shortfallMeters= armSolve.forearmReachShortfallMeters;
				sample.bRootSwitched= armSolve.bRootSwitched;
				sample.handConfidence= pose.confidence;
				sample.bHasShoulder= pose.hasShoulder;
				sample.elbowAboveShoulderMeters= sample.elbowWorld.z - pose.shoulderPositionWorld.z;

				const RecordedImuOutput& imu= frame.recorded->imu[sideIndex];
				if (imu.hasForearmPose)
				{
					const glm::vec3 forward(1.f, 0.f, 0.f);
					const float cosine= glm::dot(pose.forearmOrientationWorld * forward,
												 imu.forearmOrientationWorld * forward);
					sample.bHasImuAngle= true;
					sample.imuAngleDegrees= glm::degrees(std::acos(std::clamp(cosine, -1.f, 1.f)));
				}
				samples[sideIndex].push_back(sample);
			}
		}

		if (warningFrames > 0)
		{
			MIKAN_LOG_INFO("replay-elbow-roots")
				<< "  forearm length warning shown on " << warningFrames << " frames, asking for up to "
				<< warningNeedsMeters << " m";
		}
		else
		{
			MIKAN_LOG_INFO("replay-elbow-roots") << "  forearm length warning never shown";
		}

		for (int sideIndex= 0; sideIndex < 2; ++sideIndex)
		{
			const std::vector<ArmSample>& arm= samples[sideIndex];
			const char* sideName= TrackingJson::sideName(sideIndex);
			if (arm.empty())
			{
				MIKAN_LOG_INFO("replay-elbow-roots")
					<< "  " << sideName << ": no solved forearm in " << modelFrames << " model frames";
				continue;
			}

			std::vector<float> bends;
			std::vector<float> imuAngles;
			std::vector<float> shortfalls;
			std::vector<int> switchSamples;
			int overBend= 0;
			int largeSteps= 0;
			for (int index= 0; index < (int)arm.size(); ++index)
			{
				const ArmSample& sample= arm[index];
				bends.push_back(sample.wristBendDegrees);
				if (sample.wristBendDegrees > k_reportBendDegrees)
					overBend++;
				if (sample.shortfallMeters > ForearmReachWatch::k_minShortfallMeters &&
					sample.shortfallMeters <= forearmLength * ForearmReachWatch::k_maxShortfallFraction)
					shortfalls.push_back(sample.shortfallMeters);
				if (sample.bRootSwitched)
					switchSamples.push_back(index);
				if (sample.bHasImuAngle)
					imuAngles.push_back(sample.imuAngleDegrees);
				if (index > 0 && glm::length(sample.elbowWorld - arm[index - 1].elbowWorld) > k_reportStepMeters)
					largeSteps++;
			}

			MIKAN_LOG_INFO("replay-elbow-roots")
				<< "  " << sideName << ": " << arm.size() << " of " << modelFrames << " model frames solved"
				<< ", wrist bend p50 " << percentile(bends, 0.5f) << " p90 " << percentile(bends, 0.9f)
				<< " max " << percentile(bends, 1.f) << " deg, over " << k_reportBendDegrees << ": " << overBend
				<< ", reach short on " << shortfalls.size() << " (p90 needs "
				<< forearmLength + percentile(shortfalls, 0.9f) << " m), elbow steps over " << k_reportStepMeters << " m: " << largeSteps
				<< ", root switches: " << switchSamples.size();

			if (!imuAngles.empty())
			{
				MIKAN_LOG_INFO("replay-elbow-roots")
					<< "    against the IMU forearm on " << imuAngles.size() << " frames: p50 "
					<< percentile(imuAngles, 0.5f) << " p90 " << percentile(imuAngles, 0.9f) << " deg";
			}

			for (int switchSample : switchSamples)
			{
				int beforeCount= 0;
				int afterCount= 0;
				const float before= meanImuAngle(arm, switchSample - k_switchWindowFrames, switchSample - 1, beforeCount);
				const float after= meanImuAngle(arm, switchSample, switchSample + k_switchWindowFrames - 1, afterCount);
				const float bendBefore= switchSample > 0 ? arm[switchSample - 1].wristBendDegrees : 0.f;
				const ArmSample& held= arm[std::max(switchSample - 1, 0)];
				const ArmSample& settled= arm[std::min(switchSample + k_switchSettleFrames, (int)arm.size() - 1)];
				std::ostringstream line;
				line << "    switch at frame " << arm[switchSample].frameIndex << ": hand confidence "
					 << arm[switchSample].handConfidence << ", wrist bend " << bendBefore << " -> "
					 << arm[switchSample].wristBendDegrees << " deg";
				if (held.bHasShoulder && settled.bHasShoulder)
				{
					line << ", elbow over shoulder " << held.elbowAboveShoulderMeters << " -> "
						 << settled.elbowAboveShoulderMeters << " m";
				}
				if (beforeCount > 0 && afterCount > 0)
					line << ", against the IMU " << before << " -> " << after << " deg";
				MIKAN_LOG_INFO("replay-elbow-roots") << line.str();
			}
		}
	}

	return failedLoads == 0 ? 0 : 1;
}

MIKAN_REGISTER_TEST("--replay-elbow-roots", "Reports the body solver's elbow root choice per arm: wrist bends, reach shortfall, switches",
					eTestCategory::Tool, runReplayElbowRootsTool);
