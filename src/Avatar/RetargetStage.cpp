#include "RetargetStage.h"

#include "glm/gtc/quaternion.hpp"

#include "AvatarRetargetMath.h"
#include "AvatarSkeleton.h"
#include "MikanProfiler.h"
#include "SourcePoseInputs.h"

namespace
{
using B= eHumanoidBone;

// A resting position arm's bones part way from the ones its last carried
// values posed into the rig's rest pose, by the arm's rest blend. The rest
// pose is the front-camera pipeline's, posed with the root at the identity, so it
// is carried into the solve's world by the root's rotation. Each bone turns
// along its own arc, and a bone the rest pose leaves out (the clavicle)
// turns to the identity and is left out at rest. At a blend of 1 the bones
// are the rest pose's.
void easeArmToRest(const AvatarPose& restPose, int sideIndex, float blend, AvatarPose& ioPose)
{
	const glm::quat root= ioPose.rootRotationWorld;
	const glm::quat inverseRoot= glm::inverse(root);
	auto easeBone= [&](B bone) {
		const AvatarPose::Bone& rest= restPose.bones[(int)bone];
		AvatarPose::Bone& out= ioPose.bones[(int)bone];
		const glm::quat restDelta= rest.present ? root * rest.deltaWorld * inverseRoot : rest.deltaWorld;
		if (!(blend < 1.f))
		{
			out.present= rest.present;
			out.deltaWorld= restDelta;
			return;
		}
		if (!out.present && !rest.present)
			return;
		const glm::quat from= out.present ? out.deltaWorld : glm::quat(1.f, 0.f, 0.f, 0.f);
		out.present= true;
		out.deltaWorld= glm::slerp(from, restDelta, blend);
	};
	easeBone(AvatarRetargetMath::sideBone(sideIndex, B::LeftShoulder, B::RightShoulder));
	easeBone(AvatarRetargetMath::sideBone(sideIndex, B::LeftUpperArm, B::RightUpperArm));
	easeBone(AvatarRetargetMath::sideBone(sideIndex, B::LeftLowerArm, B::RightLowerArm));
	easeBone(AvatarRetargetMath::sideBone(sideIndex, B::LeftHand, B::RightHand));
	const int firstFinger= (int)firstHumanoidFingerBone(sideIndex);
	for (int index= 0; index < FINGER_COUNT * 3; ++index)
		easeBone((B)(firstFinger + index));
}
// One parameter at its site over the filled inputs, clamped to [minValue,
// maxValue], and what it evaluated to
float evaluateParameter(ExprParameterRunner& runner, const float* inputs, double timeSeconds, float minValue,
						float maxValue, RetargetParameterReadout& outReadout)
{
	const float value= runner.evaluate(inputs, SourcePoseInputs::k_count, timeSeconds, minValue, maxValue);
	outReadout.bEvaluated= true;
	outReadout.value= value;
	outReadout.bExpression= runner.getParameter().bUseExpression;
	outReadout.bCompiled= runner.getCompileError() == nullptr;
	outReadout.rawValue= runner.getLastUsedExpression() ? runner.getLastRawValue() : 0.f;
	return value;
}
} // namespace

float effectiveArmIkWeight(eArmMapping mapping, float ikWeight)
{
	return mapping == eArmMapping::BoneAngles ? 0.f : ikWeight;
}

ArmParameterEvaluator::ArmParameterEvaluator()
{
	setArms(RetargetStageConfig().arms);
}

void ArmParameterEvaluator::setArms(const std::array<RetargetArmSettings, 2>& arms)
{
	for (int sideIndex= 0; sideIndex < 2; ++sideIndex)
	{
		Arm& arm= m_arms[sideIndex];
		arm.elbowWeight.setParameter(arms[sideIndex].elbowWeight, SourcePoseInputs::table());
		arm.reachScale.setParameter(arms[sideIndex].reachScale, SourcePoseInputs::table());
		arm.ikWeight.setParameter(arms[sideIndex].ikWeight, SourcePoseInputs::table());
		arm.mapping= arms[sideIndex].mapping;
		arm.goalOffset= arms[sideIndex].goalOffset;
	}
}

void ArmParameterEvaluator::reset()
{
	for (Arm& arm : m_arms)
	{
		arm.elbowWeight.reset();
		arm.reachScale.reset();
		arm.ikWeight.reset();
	}
	m_bHasEpoch= false;
}

void ArmParameterEvaluator::evaluate(const SourcePose& source, std::array<AvatarRetargetArm, 2>& outArms,
									 std::array<RetargetArmReadout, 2>& outReadout)
{
	// The state belongs to one epoch of the source clock
	if (!m_bHasEpoch || source.clock.resetEpoch != m_epoch)
	{
		reset();
		m_bHasEpoch= true;
		m_epoch= source.clock.resetEpoch;
	}

	float inputs[SourcePoseInputs::k_count];
	SourcePoseInputs::fill(source, inputs);
	const double timeSeconds= source.clock.stepMs * 0.001;
	for (int sideIndex= 0; sideIndex < 2; ++sideIndex)
	{
		Arm& arm= m_arms[sideIndex];
		RetargetArmReadout& readout= outReadout[sideIndex];
		AvatarRetargetArm& out= outArms[sideIndex];
		out.elbowWeight= evaluateParameter(arm.elbowWeight, inputs, timeSeconds, 0.f, 1.f, readout.elbowWeight);
		out.reachScale= evaluateParameter(arm.reachScale, inputs, timeSeconds, 0.f, 1.f, readout.reachScale);
		// Evaluated whatever the mapping, so a function keeps its state and
		// the field shows its value
		const float ikWeight= evaluateParameter(arm.ikWeight, inputs, timeSeconds, 0.f, 1.f, readout.ikWeight);
		out.ikWeight= effectiveArmIkWeight(arm.mapping, ikWeight);
		out.goalOffset= arm.goalOffset;
	}
}

void RetargetStage::setConfig(const RetargetStageConfig& config)
{
	// A new skeleton means new lengths: the front-camera solver starts over on
	// them, and the root follow snaps to the new rest shoulders. The source
	// clocks of the position pipeline carry on, so its holds and freezes do.
	if (config.skeleton != m_config.skeleton)
	{
		m_position.resetRootFollow();
		m_frontCamera.reset();
	}
	m_config= config;
	// A changed text recompiles; an unchanged one keeps its state
	m_armParameters.setArms(m_config.arms);
}

void RetargetStage::reset()
{
	m_position.reset();
	m_frontCamera.reset();
	m_loss.reset();
	m_armParameters.reset();
}

void RetargetStage::solvePosition(const TrackingFrameResult& frame, RetargetResult& outResult)
{
	MIKAN_PROFILE_SCOPE("Position retarget");
	m_position.fillSource(frame, m_config.user, outResult.source);
	outResult.hands.poses= frame.poses;
	m_loss.apply(m_config.positionLoss, m_config.skeleton.get(), m_config.position.sides, outResult.source,
				 &outResult.hands);
	solveTarget(outResult.source, outResult.pose, &outResult.goals, &outResult.armParameters);
	outResult.bFrontCameraState= false;
	outResult.frontCameraState= FrontCameraRetarget::SolveState();
}

bool RetargetStage::solveFrontCamera(const TrackingFrameResult& camera, const FrontCameraModel& cameraModel,
								const TrackingFrameResult::HeadPose& phoneHead, double timestampMs,
								RetargetResult& outResult)
{
	outResult= RetargetResult();
	if (m_config.skeleton == nullptr)
		return false;
	const AvatarSkeleton& skeleton= *m_config.skeleton;

	m_frontCamera.measure(camera, cameraModel, phoneHead, timestampMs, skeleton, m_config.frontCamera,
						  outResult.source);
	m_loss.apply(m_config.frontCameraLoss, &skeleton, m_config.frontCamera.sides, outResult.source, nullptr);
	solveTarget(outResult.source, outResult.pose, &outResult.goals, &outResult.armParameters);
	outResult.bFrontCameraState= true;
	outResult.frontCameraState= m_frontCamera.getSolveState();
	writeFrontCameraRestReadout(outResult.source, outResult.frontCameraState);
	return true;
}

void RetargetStage::solveTarget(const SourcePose& source, AvatarPose& outPose, AvatarRetargetGoals* outGoals,
								std::array<RetargetArmReadout, 2>* outArmParameters)
{
	outPose.clear();
	if (outGoals != nullptr)
		*outGoals= AvatarRetargetGoals();
	if (outArmParameters != nullptr)
		*outArmParameters= {};
	if (m_config.skeleton == nullptr || source.pipeline == SourcePose::ePipeline::None)
		return;
	std::array<AvatarRetargetArm, 2> arms;
	std::array<RetargetArmReadout, 2> readout;
	m_armParameters.evaluate(source, arms, readout);
	AvatarRetargetGoals goals;
	if (source.pipeline == SourcePose::ePipeline::FrontCamera)
	{
		m_frontCamera.place(source, *m_config.skeleton, m_config.frontCamera, arms, outPose, &goals);
	}
	else
	{
		m_position.solve(source, *m_config.skeleton, m_config.position, arms, outPose, &goals);

		// A resting arm, posed from its last carried values, eases into the
		// rest pose the front-camera pipeline eases its arms into; the rest pose,
		// not the goal, places it. A carried arm easing out of rest is posed
		// from its measurement and blended the same way by the share of rest
		// still in it.
		AvatarPose restPose;
		bool bRestPosed= false;
		for (int sideIndex= 0; sideIndex < 2; ++sideIndex)
		{
			const SourcePose::Arm& sourceArm= source.arms[sideIndex];
			const bool bRising= (sourceArm.state == SourcePose::eGroupState::Measured ||
								  sourceArm.state == SourcePose::eGroupState::Held) &&
				sourceArm.restBlend > 0.f;
			if (sourceArm.state != SourcePose::eGroupState::Resting && !bRising)
				continue;
			if (!bRestPosed)
			{
				FrontCameraRetarget::makeRestPose(*m_config.skeleton, m_config.frontCamera, restPose);
				bRestPosed= true;
			}
			easeArmToRest(restPose, sideIndex, sourceArm.restBlend, outPose);
			if (!bRising)
				goals.bHasWristGoal[sideIndex]= false;
		}
	}

	for (int sideIndex= 0; sideIndex < 2; ++sideIndex)
	{
		readout[sideIndex].bPosed= goals.bPosed[sideIndex];
		readout[sideIndex].effectiveIkWeight= goals.ikWeight[sideIndex];
	}
	if (outGoals != nullptr)
		*outGoals= goals;
	if (outArmParameters != nullptr)
		*outArmParameters= readout;
}

void RetargetStage::resolveTarget(RetargetResult& ioResult)
{
	if (ioResult.source.pipeline == SourcePose::ePipeline::None)
		return;
	solveTarget(ioResult.source, ioResult.pose, &ioResult.goals, &ioResult.armParameters);
	// The placement writes the head's delta into the solve state
	if (ioResult.bFrontCameraState)
		ioResult.frontCameraState.headDelta= m_frontCamera.getSolveState().headDelta;
}

void RetargetStage::writeFrontCameraRestReadout(const SourcePose& source, FrontCameraRetarget::SolveState& ioState)
{
	for (int sideIndex= 0; sideIndex < 2; ++sideIndex)
	{
		const SourcePose::Arm& arm= source.arms[sideIndex];
		const bool bResting= arm.state == SourcePose::eGroupState::Resting;
		ioState.arms[sideIndex].bResting= bResting;
		ioState.arms[sideIndex].restBlend= bResting ? arm.restBlend : 0.f;
	}
}

void RetargetPlayhead::invalidate()
{
	m_timelineId= -1;
	m_frameIndex= -1;
}

bool RetargetPlayhead::seek(RetargetStage& stage, int timelineId, int frameIndex, const FrameTime& frameTimeMs,
							const SolveFrame& solveFrame, RetargetResult& ioResult)
{
	m_lastSolvedCount= 0;
	if (frameIndex < 0)
		return false;
	if (timelineId == m_timelineId && frameIndex == m_frameIndex)
		return false;

	const double targetMs= frameTimeMs(frameIndex);
	int firstFrame= frameIndex;
	const bool bStep= timelineId == m_timelineId && m_frameIndex >= 0 && frameIndex > m_frameIndex &&
		targetMs - frameTimeMs(m_frameIndex) <= kPreRollMs;
	if (bStep)
	{
		firstFrame= m_frameIndex + 1;
	}
	else
	{
		stage.reset();
		while (firstFrame > 0 && targetMs - frameTimeMs(firstFrame - 1) <= kPreRollMs)
			--firstFrame;
	}

	for (int index= firstFrame; index <= frameIndex; ++index)
		solveFrame(index, stage, ioResult);
	m_lastSolvedCount= frameIndex - firstFrame + 1;
	m_timelineId= timelineId;
	m_frameIndex= frameIndex;
	return true;
}
