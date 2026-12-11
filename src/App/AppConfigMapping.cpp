#include "AppConfig.h"

// What the stages read from the config: each stage's own config struct built
// from the project's fields. Nothing here reads a file or the system, so a
// build with no settings folder compiles it as it stands.

#include <algorithm>
#include <optional>

#include "glm/geometric.hpp"

#include "AvatarRetarget.h"
#include "AvatarRig.h"
#include "BodyPoseSolver.h" // BodyDimensions
#include "BodyPoseTracker.h" // eBodyPoseBackend
#include "FrontCameraRetarget.h"
#include "HandFusion.h" // HandFusionConfig
#include "HandPoseModel.h"
#include "RetargetChains.h"
#include "RetargetStage.h"

RetargetChains resolveRetargetChains(const AppConfig& config, const AvatarRigSettings& rig)
{
	return resolveRetargetChains(config.retargetChains.get(), config, rig);
}

RetargetChains resolveRetargetChains(const RetargetChains* block, const AppConfig& config, const AvatarRigSettings& rig)
{
	if (block != nullptr)
		return *block;
	return migrateRetargetChains(config.frontCamera.enabled, config.osc.holdOnDropoutMs, config.osc.vmcFreezeOnLoss,
								 rig.restBlendMs, {rig.sides[0].elbowHintConfidence, rig.sides[1].elbowHintConfidence});
}

AvatarRetargetConfig makeAvatarRetargetConfig(const AppConfig& config, const AvatarRigSettings& rig)
{
	using B= eHumanoidBone;
	AvatarRetargetConfig retarget;
	retarget.followShoulders= config.avatar.followShoulders;
	retarget.fixedRootPositionWorld= config.avatar.rootPositionWorld;
	retarget.fixedRootYawDegrees= config.avatar.rootYawDegrees;

	retarget.headTrimRadians= glm::radians(rig.rotationTrimDegrees[(int)B::Head]);
	for (int sideIndex= 0; sideIndex < 2; ++sideIndex)
	{
		const AvatarRigSettings::Side& rigSide= rig.sides[sideIndex];
		AvatarRetargetConfig::Side& side= retarget.sides[sideIndex];
		const B handBone= sideIndex == 0 ? B::LeftHand : B::RightHand;
		const B lowerArmBone= sideIndex == 0 ? B::LeftLowerArm : B::RightLowerArm;
		side.elbowHintOffset= rigSide.elbowHintOffset;
		side.handTrimRadians= glm::radians(rig.rotationTrimDegrees[(int)handBone]);
		side.forearmRollTrimRadians= glm::radians(rig.rotationTrimDegrees[(int)lowerArmBone].x);
		side.curlGain= rigSide.curlGain;
		side.splayGain= rigSide.splayGain;
		side.fingerEnabled= rigSide.fingerEnabled;
		side.bThumbPronationOverride= !rigSide.bThumbPronationAuto;
		side.thumbPronationRad= glm::radians(rigSide.thumbPronationDegrees);
		side.restElbowOffset= rigSide.restElbowOffset;
		side.restWristOffset= rigSide.restWristOffset;
		side.restPalmNormal= rigSide.restPalmNormal;
		side.restFingerCurlRadians= glm::radians(rigSide.restFingerCurlDegrees);
	}
	return retarget;
}

// The rig's limits are degrees; the conversion is the one the solver's
// defaults are written in, so the default limits land on the same bits
static float limitDegreesToRadians(float degrees)
{
	return degrees * glm::pi<float>() / 180.f;
}

FrontCameraRetargetConfig makeFrontCameraRetargetConfig(const AppConfig& config, const AvatarRigSettings& rig)
{
	return makeFrontCameraRetargetConfig(config, rig, resolveRetargetChains(config, rig));
}

FrontCameraRetargetConfig makeFrontCameraRetargetConfig(const AppConfig& config, const AvatarRigSettings& rig,
											  const RetargetChains& chains)
{
	FrontCameraRetargetConfig frontCamera;
	frontCamera.cameraTiltRadians= glm::radians(config.frontCamera.cameraTiltDegrees);
	frontCamera.nearPlaneReachFraction= config.frontCamera.nearPlaneReachFraction;
	frontCamera.farPlaneReachFraction= config.frontCamera.farPlaneReachFraction;
	frontCamera.neutral.present= config.frontCamera.neutralPresent;
	frontCamera.neutral.torso= config.frontCamera.neutralTorso;
	frontCamera.neutral.shoulderMidpoint= config.frontCamera.neutralShoulderMidpoint;
	frontCamera.neutral.head= config.frontCamera.neutralHead;
	frontCamera.neutral.facePresent= config.frontCamera.neutralFacePresent;
	frontCamera.neutral.face= config.frontCamera.neutralFace;
	const BodyDimensions dimensions= makeBodyDimensions(config);
	frontCamera.userShoulderWidthMeters= dimensions.shoulderWidthMeters;
	frontCamera.headWidthMeters= dimensions.headWidthMeters;
	frontCamera.noseForwardMeters= dimensions.noseForwardMeters;
	frontCamera.userUpperArmLengthMeters= dimensions.upperArmLengthMeters;
	frontCamera.userForearmLengthMeters= dimensions.forearmLengthMeters;
	// The rig adjustments are the position retarget's, one mapping
	const AvatarRetargetConfig retarget= makeAvatarRetargetConfig(config, rig);
	frontCamera.headTrimRadians= retarget.headTrimRadians;
	frontCamera.restBlendMs= chains.arms[0].loss.restBlendMs;
	frontCamera.sides= retarget.sides;
	frontCamera.headLimitRadians= limitDegreesToRadians(rig.headLimitDegrees);
	frontCamera.spineLimitRadians= limitDegreesToRadians(rig.spineLimitDegrees);
	for (int sideIndex= 0; sideIndex < 2; ++sideIndex)
		frontCamera.wristLimitRadians[sideIndex]= limitDegreesToRadians(rig.sides[sideIndex].wristLimitDegrees);
	return frontCamera;
}

RetargetStageConfig makeRetargetStageConfig(const AppConfig& config, const AvatarRigSettings& rig,
											std::shared_ptr<const AvatarSkeleton> skeleton)
{
	return makeRetargetStageConfig(config, rig, resolveRetargetChains(config, rig), std::move(skeleton));
}

RetargetStageConfig makeRetargetStageConfig(const AppConfig& config, const AvatarRigSettings& rig,
											const RetargetChains& chains,
											std::shared_ptr<const AvatarSkeleton> skeleton)
{
	RetargetStageConfig stage;
	stage.skeleton= std::move(skeleton);
	stage.position= makeAvatarRetargetConfig(config, rig);
	stage.user= makeBodyDimensions(config);
	stage.frontCamera= makeFrontCameraRetargetConfig(config, rig, chains);
	// Without an avatar the position pipeline streams the measured-length
	// skeleton, which has no rest pose to ease into
	const bool bAvatar= stage.skeleton != nullptr;
	stage.positionLoss=
		makeChainLossPolicy(chains, SourcePose::ePipeline::Position, config.osc.minConfidence, bAvatar);
	stage.frontCameraLoss= makeChainLossPolicy(chains, SourcePose::ePipeline::FrontCamera, config.osc.minConfidence, bAvatar);
	for (int sideIndex= 0; sideIndex < 2; ++sideIndex)
	{
		const RetargetChains::Arm& arm= chains.arms[sideIndex];
		stage.arms[sideIndex].elbowWeight= arm.elbowWeight;
		stage.arms[sideIndex].reachScale= arm.reachScale;
		stage.arms[sideIndex].goalOffset= arm.goalOffset;
		// As stored, in either pipeline
		stage.arms[sideIndex].mapping= arm.mapping;
		stage.arms[sideIndex].ikWeight= arm.ikWeight;
	}
	return stage;
}

BodyDimensions makeBodyDimensions(const AppConfig& config)
{
	BodyDimensions dimensions;
	dimensions.forearmLengthMeters= config.body.forearmLengthMeters;
	dimensions.upperArmLengthMeters= config.body.bDeriveUpperArmFromShoulderWidth
		? config.body.shoulderWidthMeters * config.body.upperArmPerShoulderWidth
		: config.body.upperArmLengthMeters;
	dimensions.shoulderWidthMeters= config.body.shoulderWidthMeters;
	dimensions.headWidthMeters= config.body.headWidthMeters;
	dimensions.noseForwardMeters= config.body.noseForwardMeters;
	for (int sideIndex= 0; sideIndex < 2; ++sideIndex)
	{
		const glm::vec3& seed= config.body.elbowSeedPerUpperArm[sideIndex];
		dimensions.elbowSeedOffsetMeters[sideIndex]= seed * dimensions.upperArmLengthMeters;
		dimensions.bHasElbowSeed[sideIndex]= glm::length(seed) > 1e-4f;
	}
	return dimensions;
}

bool isFrontCameraProject(const AppConfig& config)
{
	return config.frontCamera.enabled;
}

std::optional<eBodyPoseBackend> getBodyPoseBackend(const AppConfig& config, int cameraIndex)
{
	return getBodyPoseBackend(config, cameraIndex, config.frontCamera.cameraIndex);
}

std::optional<eBodyPoseBackend> getBodyPoseBackend(const AppConfig& config, int cameraIndex, int frontCameraIndex)
{
	if (cameraIndex < 0 || cameraIndex >= (int)config.cameraCount())
		return std::nullopt;
	// The front-camera solve reads the whole-body model's shoulders, ears, face
	// and hand blocks, and nothing in a front-camera project reads another
	// camera's body
	if (isFrontCameraProject(config))
	{
		if (cameraIndex == frontCameraIndex)
			return eBodyPoseBackend::Rtmw3dWholeBody;
		return std::nullopt;
	}
	// No multi-camera solver reads the whole-body model's depth or its face
	// and hand blocks, so the lighter body model runs
	if (config.camera(cameraIndex).bodyPose.enabled)
		return eBodyPoseBackend::RtmPoseBody;
	return std::nullopt;
}

void clearFrontCameraNeutral(FrontCameraConfig& frontCamera)
{
	frontCamera.neutralPresent= false;
	frontCamera.neutralTorso= glm::quat(1.f, 0.f, 0.f, 0.f);
	frontCamera.neutralShoulderMidpoint= glm::vec3(0.f);
	frontCamera.neutralHead= glm::quat(1.f, 0.f, 0.f, 0.f);
	frontCamera.neutralFacePresent= false;
	frontCamera.neutralFace= WholeBodyFaceRatios();
}

bool removeCamera(AppConfig& config, int cameraIndex)
{
	if (cameraIndex <= 0 || cameraIndex >= (int)config.cameraCount())
		return false;
	config.cameras.erase(config.cameras.begin() + cameraIndex);

	FrontCameraConfig& frontCamera= config.frontCamera;
	if (cameraIndex < frontCamera.cameraIndex)
	{
		// The same physical camera keeps the role under its new index
		--frontCamera.cameraIndex;
		return false;
	}
	if (cameraIndex == frontCamera.cameraIndex)
	{
		// The neutral belongs to the camera it was captured through
		frontCamera.cameraIndex= 0;
		clearFrontCameraNeutral(frontCamera);
		return true;
	}
	return false;
}

HandFusionConfig makeHandFusionConfig(const AppConfig& config)
{
	HandFusionConfig fusionConfig;
	fusionConfig.stalenessWindowMs= config.fusion.stalenessWindowMs;
	fusionConfig.wristMatchMaxDistM= config.fusion.wristMatchMaxDistM;
	fusionConfig.jitterReferenceM= config.fusion.jitterReferenceMm * 0.001f;
	fusionConfig.triangulationMaxResidualPx= config.fusion.triangulationMaxResidualPx;
	fusionConfig.residualReferencePx= config.fusion.residualReferencePx;
	for (int sideIndex= 0; sideIndex < 2; ++sideIndex)
	{
		fusionConfig.bHasFusedRestAngles[sideIndex]= config.fusedRestAngles.present[sideIndex];
		fusionConfig.fusedRestAngles[sideIndex]= config.fusedRestAngles.angles[sideIndex];
	}

	fusionConfig.estimator.palmPosSigmaMPerS= config.fusion.estimatorPalmPosSigmaMPerS;
	fusionConfig.estimator.palmRotSigmaRadPerS= config.fusion.estimatorPalmRotSigmaRadPerS;
	fusionConfig.estimator.angleSigmaRadPerS= config.fusion.estimatorAngleSigmaRadPerS;
	fusionConfig.estimator.pixelSigmaPx= config.fusion.estimatorPixelSigmaPx;
	fusionConfig.estimator.huberDeltaPx= config.fusion.estimatorHuberDeltaPx;
	fusionConfig.estimator.maxIterations= config.fusion.estimatorMaxIterations;
	fusionConfig.estimator.maxResidualPx= config.fusion.estimatorMaxResidualPx;
	fusionConfig.estimator.maxStepMetersPerS= config.fusion.estimatorMaxStepMetersPerS;
	fusionConfig.estimator.jointLimitsEnabled= config.fusion.estimatorJointLimitsEnabled;
	fusionConfig.estimator.jointLimitSigmaRad= config.fusion.estimatorJointLimitSigmaRad;
	fusionConfig.estimator.monoDepthAnchorSigmaM= config.fusion.estimatorMonoDepthAnchorSigmaM;
	for (int sideIndex= 0; sideIndex < 2; ++sideIndex)
	{
		HandStateEstimatorConfig::AnglePrior& prior= fusionConfig.estimator.anglePrior[sideIndex];
		prior.present= config.anglePrior.present[sideIndex];
		prior.weight= config.fusion.estimatorAnglePriorWeight;
		if (prior.present)
		{
			prior.mean= config.anglePrior.mean[sideIndex];
			prior.precision= config.anglePrior.precision[sideIndex];
		}
	}
	// The estimator's measurement window and reacquisition gap follow the
	// fusion staleness window (same rationale as the candidate gate and the
	// jitter trackers) rather than being their own knobs
	fusionConfig.estimator.measurementWindowMs= config.fusion.stalenessWindowMs;
	fusionConfig.estimator.resetGapMs= 4.0 * config.fusion.stalenessWindowMs;
	return fusionConfig;
}

