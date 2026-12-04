#include "AppConfig.h"

#include <algorithm>
#include <ctime>
#include <filesystem>
#include <cstdlib>
#include <fstream>

#if defined(_WIN32)
#include <windows.h>
#include <shlobj.h>
#endif

#include "glm/geometric.hpp"
#include "nlohmann/json.hpp"

#include "AvatarRetarget.h"
#include "AvatarRig.h"
#include "BodyPoseSolver.h" // BodyDimensions
#include "BodyPoseTracker.h" // eBodyPoseBackend
#include "FrontCameraRetarget.h"
#include "HandFusion.h" // HandFusionConfig
#include "HandPoseModel.h"
#include "Logger.h"
#include "OSUtils.h"
#include "RetargetChains.h"
#include "RetargetStage.h"

using json= nlohmann::json;

static constexpr int k_configVersion= 3;
static constexpr float k_autoSaveCooldownSeconds= 3.f;

// -- json helpers ----
static json quatToJson(const glm::quat& q)
{
	return json::array({q.x, q.y, q.z, q.w});
}

static bool quatFromJson(const json& parent, const char* key, glm::quat& outQuat)
{
	if (!parent.contains(key) || !parent[key].is_array() || parent[key].size() != 4)
		return false;
	const json& q= parent[key];
	outQuat= glm::quat((float)q[3], (float)q[0], (float)q[1], (float)q[2]);
	return true;
}

static json vec3ToJson(const glm::vec3& v)
{
	return json::array({v.x, v.y, v.z});
}

static bool vec3FromJson(const json& parent, const char* key, glm::vec3& outVec)
{
	if (!parent.contains(key) || !parent[key].is_array() || parent[key].size() != 3)
		return false;
	const json& v= parent[key];
	outVec= glm::vec3((float)v[0], (float)v[1], (float)v[2]);
	return true;
}

// The face shape ratios of a neutral capture. The sided ratios are [left, right].
static json faceRatiosToJson(const WholeBodyFaceRatios& ratios)
{
	return {
		{"eyeOpenness", json::array({ratios.eyeOpenness[0], ratios.eyeOpenness[1]})},
		{"mouthOpen", ratios.mouthOpen},
		{"mouthWidth", ratios.mouthWidth},
		{"mouthCornerLift", json::array({ratios.mouthCornerLift[0], ratios.mouthCornerLift[1]})},
		{"browHeight", json::array({ratios.browHeight[0], ratios.browHeight[1]})},
		{"browInnerHeight", ratios.browInnerHeight},
	};
}

static bool faceRatiosFromJson(const json& j, WholeBodyFaceRatios& outRatios)
{
	auto pair= [&](const char* key, float* outPair) {
		if (!j.contains(key) || !j[key].is_array() || j[key].size() != 2)
			return false;
		outPair[0]= (float)j[key][0];
		outPair[1]= (float)j[key][1];
		return true;
	};
	WholeBodyFaceRatios ratios;
	if (!j.is_object() || !pair("eyeOpenness", ratios.eyeOpenness) || !pair("mouthCornerLift", ratios.mouthCornerLift) ||
		!pair("browHeight", ratios.browHeight))
		return false;
	ratios.mouthOpen= j.value("mouthOpen", 0.f);
	ratios.mouthWidth= j.value("mouthWidth", 0.f);
	ratios.browInnerHeight= j.value("browInnerHeight", 0.f);
	ratios.valid= true;
	outRatios= ratios;
	return true;
}

static json matrix3dToJson(const MikanMatrix3d& m)
{
	return json::array({m.x0, m.x1, m.x2, m.y0, m.y1, m.y2, m.z0, m.z1, m.z2});
}

static void matrix3dFromJson(const json& j, MikanMatrix3d& m)
{
	if (!j.is_array() || j.size() != 9)
		return;
	m.x0= j[0]; m.x1= j[1]; m.x2= j[2];
	m.y0= j[3]; m.y1= j[4]; m.y2= j[5];
	m.z0= j[6]; m.z1= j[7]; m.z2= j[8];
}

static json dmat4ToJson(const glm::dmat4& m)
{
	json arr= json::array();
	for (int c= 0; c < 4; ++c)
		for (int r= 0; r < 4; ++r)
			arr.push_back(m[c][r]);
	return arr;
}

static void dmat4FromJson(const json& j, glm::dmat4& m)
{
	if (!j.is_array() || j.size() != 16)
		return;
	int i= 0;
	for (int c= 0; c < 4; ++c)
		for (int r= 0; r < 4; ++r)
			m[c][r]= j[i++];
}

static json distortionToJson(const MikanDistortionCoefficients& d)
{
	return json::array({d.k1, d.k2, d.k3, d.k4, d.k5, d.k6, d.p1, d.p2});
}

static void distortionFromJson(const json& j, MikanDistortionCoefficients& d)
{
	if (!j.is_array() || j.size() != 8)
		return;
	d.k1= j[0]; d.k2= j[1]; d.k3= j[2]; d.k4= j[3];
	d.k5= j[4]; d.k6= j[5]; d.p1= j[6]; d.p2= j[7];
}

static json restAnglesToJson(const RestAnglesConfig& restAngles)
{
	json out= json::object();
	for (int sideIndex= 0; sideIndex < 2; ++sideIndex)
	{
		if (!restAngles.present[sideIndex])
			continue;
		json values= json::array();
		for (int finger= 0; finger < FINGER_COUNT; ++finger)
		{
			const FingerAngles& angles= restAngles.angles[sideIndex][finger];
			values.push_back(angles.lateral);
			values.push_back(angles.proximal);
			values.push_back(angles.intermediate);
			values.push_back(angles.distal);
		}
		out[sideIndex == 0 ? "left" : "right"]= values;
	}
	return out;
}

// Per side: 5 finger bases (xyz) then 5 phalanx triples, so 30 floats.
// neutralDirInPalm is rebuilt from the bases rather than stored.
static json handSkeletonToJson(const HandSkeletonConfig& handSkeleton)
{
	json out= json::object();
	for (int sideIndex= 0; sideIndex < 2; ++sideIndex)
	{
		if (!handSkeleton.present[sideIndex])
			continue;
		const HandSkeleton& skeleton= handSkeleton.skeleton[sideIndex];
		json values= json::array();
		for (int finger= 0; finger < FINGER_COUNT; ++finger)
		{
			const glm::vec3& base= skeleton.baseInPalm[finger];
			values.push_back(base.x);
			values.push_back(base.y);
			values.push_back(base.z);
		}
		for (int finger= 0; finger < FINGER_COUNT; ++finger)
			for (int phalanx= 0; phalanx < 3; ++phalanx)
				values.push_back(skeleton.phalanxLengths[finger][phalanx]);
		out[sideIndex == 0 ? "left" : "right"]= values;
	}
	return out;
}

static void handSkeletonFromJson(const json& hs, HandSkeletonConfig& outHandSkeleton)
{
	constexpr size_t kValueCount= FINGER_COUNT * 3 + FINGER_COUNT * 3;
	for (int sideIndex= 0; sideIndex < 2; ++sideIndex)
	{
		const char* key= sideIndex == 0 ? "left" : "right";
		outHandSkeleton.present[sideIndex]= false;
		if (!hs.contains(key) || !hs[key].is_array() || hs[key].size() != kValueCount)
			continue;

		HandSkeleton& skeleton= outHandSkeleton.skeleton[sideIndex];
		for (int finger= 0; finger < FINGER_COUNT; ++finger)
		{
			skeleton.baseInPalm[finger]= glm::vec3(hs[key][finger * 3 + 0], hs[key][finger * 3 + 1],
												   hs[key][finger * 3 + 2]);
		}
		for (int finger= 0; finger < FINGER_COUNT; ++finger)
			for (int phalanx= 0; phalanx < 3; ++phalanx)
				skeleton.phalanxLengths[finger][phalanx]= hs[key][FINGER_COUNT * 3 + finger * 3 + phalanx];

		skeleton.neutralDirInPalm= HandPoseModel::makeDefaultNeutralDirections(skeleton);
		outHandSkeleton.present[sideIndex]= true;
	}
}

static json anglePriorToJson(const AnglePriorConfig& anglePrior)
{
	json out= json::object();
	for (int sideIndex= 0; sideIndex < 2; ++sideIndex)
	{
		if (!anglePrior.present[sideIndex])
			continue;
		json side= json::object();
		side["mean"]= anglePrior.mean[sideIndex];
		side["precision"]= anglePrior.precision[sideIndex];
		out[sideIndex == 0 ? "left" : "right"]= side;
	}
	return out;
}

static void anglePriorFromJson(const json& ap, AnglePriorConfig& outAnglePrior)
{
	constexpr int kAngles= AnglePriorConfig::k_angleCount;
	for (int sideIndex= 0; sideIndex < 2; ++sideIndex)
	{
		const char* key= sideIndex == 0 ? "left" : "right";
		outAnglePrior.present[sideIndex]= false;
		if (!ap.contains(key))
			continue;
		const json& side= ap[key];
		const json& mean= side.value("mean", json::array());
		const json& precision= side.value("precision", json::array());
		if (!mean.is_array() || mean.size() != kAngles ||
			!precision.is_array() || precision.size() != kAngles * kAngles)
			continue;
		// Non-finite floats serialize as null; a null anywhere invalidates the
		// side rather than silently zeroing one precision entry
		auto readFloat= [](const json& v, bool& ok) {
			if (!v.is_number())
			{
				ok= false;
				return 0.f;
			}
			return v.get<float>();
		};
		bool bAllFinite= true;
		for (int i= 0; i < kAngles; ++i)
			outAnglePrior.mean[sideIndex][i]= readFloat(mean[i], bAllFinite);
		for (int i= 0; i < kAngles * kAngles; ++i)
			outAnglePrior.precision[sideIndex][i]= readFloat(precision[i], bAllFinite);
		outAnglePrior.present[sideIndex]= bAllFinite;
	}
}

static void restAnglesFromJson(const json& ra, RestAnglesConfig& outRestAngles)
{
	for (int sideIndex= 0; sideIndex < 2; ++sideIndex)
	{
		const char* key= sideIndex == 0 ? "left" : "right";
		outRestAngles.present[sideIndex]= false;
		if (!ra.contains(key) || !ra[key].is_array() || ra[key].size() != FINGER_COUNT * 4)
			continue;
		for (int finger= 0; finger < FINGER_COUNT; ++finger)
		{
			FingerAngles& angles= outRestAngles.angles[sideIndex][finger];
			angles.lateral= ra[key][finger * 4 + 0];
			angles.proximal= ra[key][finger * 4 + 1];
			angles.intermediate= ra[key][finger * 4 + 2];
			angles.distal= ra[key][finger * 4 + 3];
		}
		outRestAngles.present[sideIndex]= true;
	}
}

// -- camera profile (de)serialization ----
static void cameraProfileFromJson(const json& j, CameraProfile& profile)
{
	const json& v= j.value("video", json::object());
	profile.video.deviceName= v.value("deviceName", "");
	profile.video.devicePath= v.value("devicePath", "");
	profile.video.modeName= v.value("modeName", "");

	const json& in= j.value("intrinsics", json::object());
	profile.intrinsics.present= in.value("present", false);
	profile.intrinsics.reprojectionError= in.value("reprojectionError", 0.0);
	const std::string intrinsicsSource= in.value("source", "calibrated");
	profile.intrinsics.source= intrinsicsSource == "table"	   ? eIntrinsicsSource::Table
							   : intrinsicsSource == "nominal" ? eIntrinsicsSource::Nominal
															   : eIntrinsicsSource::Calibrated;
	MikanMonoIntrinsics& mono= profile.intrinsics.intrinsics;
	mono.pixel_width= in.value("width", 0.0);
	mono.pixel_height= in.value("height", 0.0);
	mono.aspect_ratio= in.value("aspectRatio", 0.0);
	mono.hfov= in.value("hfov", 0.0);
	mono.vfov= in.value("vfov", 0.0);
	mono.znear= in.value("znear", 0.1);
	mono.zfar= in.value("zfar", 20.0);
	if (in.contains("distortedCameraMatrix"))
		matrix3dFromJson(in["distortedCameraMatrix"], mono.distorted_camera_matrix);
	if (in.contains("undistortedCameraMatrix"))
		matrix3dFromJson(in["undistortedCameraMatrix"], mono.undistorted_camera_matrix);
	if (in.contains("distortion"))
		distortionFromJson(in["distortion"], mono.distortion_coefficients);


	const json& bp= j.value("bodyPose", json::object());
	profile.bodyPose.enabled= bp.value("enabled", false);
	profile.bodyPose.poseFrameDivider= bp.value("poseFrameDivider", 1);
	profile.bodyPose.detectorIntervalFrames= bp.value("detectorIntervalFrames", 20);

	const json& lift= j.value("liftDepthScale", json::array());
	for (int sideIndex= 0; sideIndex < 2; ++sideIndex)
	{
		profile.liftDepthScale[sideIndex]=
			lift.is_array() && (int)lift.size() > sideIndex ? lift[sideIndex].get<float>() : 1.f;
	}

	const json& ex= j.value("extrinsics", json::object());
	profile.extrinsics.present= ex.value("present", false);
	profile.extrinsics.patternReprojectionErrorPx= ex.value("patternReprojectionErrorPx", 0.0);
	profile.extrinsics.patternCornerCount= ex.value("patternCornerCount", 0);
	profile.extrinsics.markerId= ex.value("markerId", 0);
	profile.extrinsics.markerLengthMM= ex.value("markerLengthMm", 100.0);
	if (ex.contains("markerFromCamera"))
		dmat4FromJson(ex["markerFromCamera"], profile.extrinsics.markerFromCamera);
}

static json cameraProfileToJson(const CameraProfile& profile)
{
	const MikanMonoIntrinsics& mono= profile.intrinsics.intrinsics;
	return {
		{"video",
		 {
			 {"deviceName", profile.video.deviceName},
			 {"devicePath", profile.video.devicePath},
			 {"modeName", profile.video.modeName},
		 }},
		{"intrinsics",
		 {
			 {"present", profile.intrinsics.present},
			 {"reprojectionError", profile.intrinsics.reprojectionError},
			 {"source", profile.intrinsics.source == eIntrinsicsSource::Table	  ? "table"
						: profile.intrinsics.source == eIntrinsicsSource::Nominal ? "nominal"
																				  : "calibrated"},
			 {"width", mono.pixel_width},
			 {"height", mono.pixel_height},
			 {"aspectRatio", mono.aspect_ratio},
			 {"hfov", mono.hfov},
			 {"vfov", mono.vfov},
			 {"znear", mono.znear},
			 {"zfar", mono.zfar},
			 {"distortedCameraMatrix", matrix3dToJson(mono.distorted_camera_matrix)},
			 {"undistortedCameraMatrix", matrix3dToJson(mono.undistorted_camera_matrix)},
			 {"distortion", distortionToJson(mono.distortion_coefficients)},
		 }},
		{"bodyPose",
		 {
			 {"enabled", profile.bodyPose.enabled},
			 {"poseFrameDivider", profile.bodyPose.poseFrameDivider},
			 {"detectorIntervalFrames", profile.bodyPose.detectorIntervalFrames},
		 }},
		{"liftDepthScale", {profile.liftDepthScale[0], profile.liftDepthScale[1]}},
		{"extrinsics",
		 {
			 {"present", profile.extrinsics.present},
			 {"patternReprojectionErrorPx", profile.extrinsics.patternReprojectionErrorPx},
			 {"patternCornerCount", profile.extrinsics.patternCornerCount},
			 {"markerId", profile.extrinsics.markerId},
			 {"markerLengthMm", profile.extrinsics.markerLengthMM},
			 {"markerFromCamera", dmat4ToJson(profile.extrinsics.markerFromCamera)},
		 }},
	};
}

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

// -- AppConfig ----
std::string AppConfig::getLegacyConfigFilePath()
{
	// The user's settings folder: Roaming AppData on Windows, the XDG config
	// folder on Linux ($XDG_CONFIG_HOME, else ~/.config)
	std::filesystem::path configDir;
#if defined(_WIN32)
	PWSTR appDataPath= nullptr;
	if (SUCCEEDED(SHGetKnownFolderPath(FOLDERID_RoamingAppData, 0, nullptr, &appDataPath)))
	{
		configDir= std::filesystem::path(appDataPath) / "MikanTrack";
		CoTaskMemFree(appDataPath);
	}
#else
	const char* xdgConfigHome= std::getenv("XDG_CONFIG_HOME");
	const char* home= std::getenv("HOME");
	if (xdgConfigHome != nullptr && xdgConfigHome[0] != '\0')
		configDir= std::filesystem::path(xdgConfigHome) / "MikanTrack";
	else if (home != nullptr && home[0] != '\0')
		configDir= std::filesystem::path(home) / ".config" / "MikanTrack";
#endif
	if (configDir.empty())
		configDir= std::filesystem::current_path();

	std::error_code ec;
	std::filesystem::create_directories(configDir, ec);

	return (configDir / "config.json").string();
}

std::filesystem::path AppConfig::getProjectDirectory() const
{
	if (!m_projectFilePath.empty())
		return m_projectFilePath.parent_path();

	return std::filesystem::path(getLegacyConfigFilePath()).parent_path();
}

std::string AppConfig::makeDumpDirectoryPath() const
{
	const std::filesystem::path projectDir= getProjectDirectory();

	const std::time_t now= std::time(nullptr);
	std::tm local{};
	OSUtils::toLocalTime(now, local);
	char stamp[32];
	std::strftime(stamp, sizeof(stamp), "%Y-%m-%d_%H-%M-%S", &local);

	return (projectDir / "dumps" / stamp).string();
}

std::string AppConfig::getRecordingsDirectoryPath() const
{
	return (getProjectDirectory() / "recordings").string();
}

std::string AppConfig::makeRecordingFilePath() const
{
	const std::filesystem::path recordingsDir(getRecordingsDirectoryPath());
	std::error_code ec;
	std::filesystem::create_directories(recordingsDir, ec);

	const std::time_t now= std::time(nullptr);
	std::tm local{};
	OSUtils::toLocalTime(now, local);
	char stamp[32];
	std::strftime(stamp, sizeof(stamp), "%Y-%m-%d_%H-%M-%S", &local);

	return (recordingsDir / (std::string(stamp) + ".jsonl")).string();
}

// Applies a parsed config JSON onto the config object (shared by load() and
// loadFromJsonString()). Throws on malformed structure; the callers own the
// error handling and camera-list guarantee.
static void applyConfigJson(AppConfig& config, const json& j);

bool AppConfig::load(const std::filesystem::path& path)
{
	// Remember the path even when the file is missing or corrupt, so save()
	// and the dump/recording paths target it from here on
	m_projectFilePath= path;

	std::ifstream file(path);
	if (!file.is_open())
	{
		MIKAN_LOG_INFO("AppConfig::load") << "No config found at " << path << ", using defaults";
		return false;
	}

	try
	{
		json j;
		file >> j;
		applyConfigJson(*this, j);
	}
	catch (const std::exception& e)
	{
		MIKAN_LOG_ERROR("AppConfig::load") << "Failed to parse " << path << ": " << e.what();
		if (cameras.empty())
			cameras.emplace_back();
		return false;
	}

	MIKAN_LOG_INFO("AppConfig::load") << "Loaded config from " << path;
	return true;
}

bool AppConfig::loadFromJsonString(const std::string& jsonText)
{
	try
	{
		applyConfigJson(*this, json::parse(jsonText));
	}
	catch (const std::exception& e)
	{
		MIKAN_LOG_ERROR("AppConfig::loadFromJsonString") << "Failed to parse: " << e.what();
		if (cameras.empty())
			cameras.emplace_back();
		return false;
	}
	return true;
}

static void applyConfigJson(AppConfig& config, const json& j)
{
	config.cameras.clear();
	if (j.contains("cameras") && j["cameras"].is_array())
	{
		for (const json& cameraJson : j["cameras"])
		{
			CameraProfile profile;
			cameraProfileFromJson(cameraJson, profile);
			config.cameras.push_back(profile);
		}
	}
	else
	{
		// v1 migration: the old schema kept a single camera's video/
		// intrinsics/extrinsics at the top level - fold into cameras[0]
		CameraProfile profile;
		cameraProfileFromJson(j, profile);
		config.cameras.push_back(profile);
		MIKAN_LOG_INFO("AppConfig::load") << "Migrated v1 single-camera config to camera list";
	}
	if (config.cameras.empty())
		config.cameras.emplace_back();

	const json& fu= j.value("fusion", json::object());
	config.fusion.stalenessWindowMs= fu.value("stalenessWindowMs", 66.0);
	config.fusion.wristMatchMaxDistM= fu.value("wristMatchMaxDistM", 0.25f);
	config.fusion.jitterReferenceMm= fu.value("jitterReferenceMm", 15.f);
	config.fusion.triangulationMaxResidualPx= fu.value("triangulationMaxResidualPx", 25.f);
	config.fusion.residualReferencePx= fu.value("residualReferencePx", 8.f);
	config.fusion.estimatorPalmPosSigmaMPerS= fu.value("estimatorPalmPosSigmaMPerS", 0.3f);
	config.fusion.estimatorPalmRotSigmaRadPerS= fu.value("estimatorPalmRotSigmaRadPerS", 2.f);
	config.fusion.estimatorAngleSigmaRadPerS= fu.value("estimatorAngleSigmaRadPerS", 2.5f);
	config.fusion.estimatorPixelSigmaPx= fu.value("estimatorPixelSigmaPx", 2.f);
	config.fusion.estimatorHuberDeltaPx= fu.value("estimatorHuberDeltaPx", 10.f);
	config.fusion.estimatorMaxIterations= fu.value("estimatorMaxIterations", 4);
	config.fusion.estimatorMaxResidualPx= fu.value("estimatorMaxResidualPx", 25.f);
	config.fusion.estimatorMaxStepMetersPerS= fu.value("estimatorMaxStepMetersPerS", 4.f);
	config.fusion.estimatorJointLimitsEnabled= fu.value("estimatorJointLimitsEnabled", true);
	config.fusion.estimatorJointLimitSigmaRad= fu.value("estimatorJointLimitSigmaRad", 0.05f);
	config.fusion.estimatorMonoDepthAnchorSigmaM= fu.value("estimatorMonoDepthAnchorSigmaM", 0.01f);
	config.fusion.estimatorAnglePriorWeight= fu.value("estimatorAnglePriorWeight", 0.3f);

	restAnglesFromJson(j.value("fusedRestAngles", json::object()), config.fusedRestAngles);
	anglePriorFromJson(j.value("anglePrior", json::object()), config.anglePrior);
	handSkeletonFromJson(j.value("handSkeleton", json::object()), config.handSkeleton);

	const json& eq= j.value("extrinsicsQuality", json::object());
	config.extrinsicsQuality.present= eq.value("present", false);
	config.extrinsicsQuality.pairCount= eq.value("pairCount", 0);
	config.extrinsicsQuality.worstPairCameraA= eq.value("worstPairCameraA", -1);
	config.extrinsicsQuality.worstPairCameraB= eq.value("worstPairCameraB", -1);
	config.extrinsicsQuality.worstPairSharedCorners= eq.value("worstPairSharedCorners", 0);
	config.extrinsicsQuality.worstPairReprojectionRmsPx= eq.value("worstPairReprojectionRmsPx", 0.0);
	config.extrinsicsQuality.worstPairSpacingErrorMm= eq.value("worstPairSpacingErrorMm", 0.0);
	config.extrinsicsQuality.worstPairSpacingScale= eq.value("worstPairSpacingScale", 1.0);
	config.extrinsicsQuality.worstPairPlanarityRmsMm= eq.value("worstPairPlanarityRmsMm", 0.0);

	const json& fc= j.value("face", json::object());
	config.face.enabled= fc.value("enabled", false);
	config.face.port= fc.value("port", 49983);
	config.face.phoneAddress= fc.value("phoneAddress", std::string("255.255.255.255"));
	config.face.headAnchorPresent= false;
	if (fc.contains("headAnchor") && fc["headAnchor"].is_array() && fc["headAnchor"].size() == 4)
	{
		const json& anchor= fc["headAnchor"];
		config.face.headAnchor= glm::quat((float)anchor[3], (float)anchor[0], (float)anchor[1], (float)anchor[2]);
		config.face.headAnchorPresent= true;
	}

	const json& bl= j.value("blink", json::object());
	config.blink= BlinkConfig();
	config.blink.syncEyes= bl.value("syncEyes", config.blink.syncEyes);
	config.blink.winkThreshold= std::clamp(bl.value("winkThreshold", config.blink.winkThreshold),
											BlinkConfig::k_minWinkThreshold, BlinkConfig::k_maxWinkThreshold);
	config.blink.clarity=
		std::clamp(bl.value("clarity", config.blink.clarity), BlinkConfig::k_minClarity, BlinkConfig::k_maxClarity);
	config.blink.sensitivity= std::clamp(bl.value("sensitivity", config.blink.sensitivity),
										  BlinkConfig::k_minSensitivity, BlinkConfig::k_maxSensitivity);

	const json& au= j.value("audio", json::object());
	config.audio.enabled= au.value("enabled", false);
	config.audio.deviceName= au.value("deviceName", std::string());
	config.audio.gainDb= au.value("gainDb", 0.f);
	config.audio.gateDbfs= au.value("gateDbfs", -45.f);
	config.audio.model= eMouthModel::Mfcc;
	parseMouthModel(au.value("model", std::string()), config.audio.model);
	config.audio.profilePath= au.value("profilePath", std::string());
	const json& smoothing= au.value("smoothingMs", json::object());
	for (int modelIndex= 0; modelIndex < MOUTH_MODEL_COUNT; ++modelIndex)
	{
		config.audio.smoothingMs[(size_t)modelIndex]= std::clamp(
			smoothing.value(mouthModelName((eMouthModel)modelIndex), MOUTH_SMOOTHING_DEFAULT_MS[modelIndex]), 0.f,
			MOUTH_SMOOTHING_MAX_MS);
	}
	config.audio.ovrSmoothing=
		std::clamp(au.value("ovrSmoothing", OVR_SMOOTHING_DEFAULT), OVR_SMOOTHING_MIN, OVR_SMOOTHING_MAX);

	const json& im= j.value("imu", json::object());
	config.imu.enabled= im.value("enabled", true);
	config.imu.visionYawSigma= im.value("visionYawSigma", 0.35f);
	config.imu.swapSides= im.value("swapSides", false);
	for (int sideIndex= 0; sideIndex < 2; ++sideIndex)
	{
		const char* key= sideIndex == 0 ? "mountingLeft" : "mountingRight";
		config.imu.mountingPresent[sideIndex]= false;
		if (!im.contains(key) || !im[key].is_array() || im[key].size() != 4)
			continue;
		config.imu.forearmToSensor[sideIndex]=
			glm::quat((float)im[key][3], (float)im[key][0], (float)im[key][1], (float)im[key][2]);
		config.imu.mountingPresent[sideIndex]= true;
	}

	// Legacy configs kept the forearm length on the imu block
	const json& bd= j.value("body", json::object());
	config.body.forearmLengthMeters=
		bd.value("forearmLengthMeters", im.value("forearmLengthMeters", 0.25f));
	config.body.upperArmLengthMeters= bd.value("upperArmLengthMeters", 0.30f);
	config.body.bDeriveUpperArmFromShoulderWidth= bd.value("deriveUpperArmFromShoulderWidth", true);
	config.body.upperArmPerShoulderWidth= bd.value("upperArmPerShoulderWidth", 1.05f);
	config.body.shoulderWidthMeters= bd.value("shoulderWidthMeters", 0.40f);
	config.body.headWidthMeters= bd.value("headWidthMeters", 0.15f);
	config.body.noseForwardMeters= bd.value("noseForwardMeters", 0.11f);
	config.body.elbowSeedPerUpperArm= {glm::vec3(0.f), glm::vec3(0.f)};
	if (bd.contains("elbowSeedPerUpperArm") && bd["elbowSeedPerUpperArm"].is_array() &&
		bd["elbowSeedPerUpperArm"].size() == 2)
	{
		const json& seeds= bd["elbowSeedPerUpperArm"];
		bool bValid= true;
		for (const json& seed : seeds)
		{
			bValid&= seed.is_array() && seed.size() == 3 &&
				seed[0].is_number() && seed[1].is_number() && seed[2].is_number();
		}
		if (bValid)
		{
			for (int sideIndex= 0; sideIndex < 2; ++sideIndex)
			{
				const json& seed= seeds[sideIndex];
				config.body.elbowSeedPerUpperArm[sideIndex]= glm::vec3((float)seed[0], (float)seed[1], (float)seed[2]);
			}
		}
	}

	const json& rec= j.value("recording", json::object());
	config.recording.recordRawFrames= rec.value("recordRawFrames", false);
	config.recording.jpegQuality= rec.value("jpegQuality", 85);

	const json& av= j.value("avatar", json::object());
	config.avatar.modelPath= av.value("modelPath", "");
	config.avatar.showInScene= av.value("showInScene", true);
	config.avatar.followShoulders= av.value("followShoulders", true);
	config.avatar.rootPositionWorld= glm::vec3(0.f);
	if (av.contains("rootPosition") && av["rootPosition"].is_array() && av["rootPosition"].size() == 3)
	{
		config.avatar.rootPositionWorld=
			glm::vec3((float)av["rootPosition"][0], (float)av["rootPosition"][1], (float)av["rootPosition"][2]);
	}
	config.avatar.rootYawDegrees= av.value("rootYawDegrees", 0.f);
	config.avatar.customPoseId= av.value("customPose", "");

	// Version 2 and older named the section for the retarget, "direct"
	const json dr= j.contains("frontCamera") ? j.at("frontCamera") : j.value("direct", json::object());
	config.frontCamera= FrontCameraConfig();
	config.frontCamera.enabled= dr.value("enabled", false);
	config.frontCamera.cameraIndex= dr.value("cameraIndex", 0);
	config.frontCamera.cameraTiltDegrees= dr.value("cameraTiltDegrees", config.frontCamera.cameraTiltDegrees);
	config.frontCamera.nearPlaneReachFraction= dr.value("nearPlaneReachFraction", config.frontCamera.nearPlaneReachFraction);
	config.frontCamera.farPlaneReachFraction= dr.value("farPlaneReachFraction", config.frontCamera.farPlaneReachFraction);
	if (dr.value("neutralPresent", false))
	{
		FrontCameraConfig& frontCamera= config.frontCamera;
		frontCamera.neutralPresent= quatFromJson(dr, "neutralTorso", frontCamera.neutralTorso) &&
			vec3FromJson(dr, "neutralShoulderMidpoint", frontCamera.neutralShoulderMidpoint);
		quatFromJson(dr, "neutralHead", frontCamera.neutralHead);
		if (frontCamera.neutralPresent && dr.contains("neutralFace"))
			frontCamera.neutralFacePresent= faceRatiosFromJson(dr["neutralFace"], frontCamera.neutralFace);
	}

	// The front camera index always names a camera the config has. A
	// neutral captured through another camera does not carry over.
	const int lastCameraIndex= (int)config.cameraCount() - 1;
	if (config.frontCamera.cameraIndex < 0 || config.frontCamera.cameraIndex > lastCameraIndex)
	{
		const int storedIndex= config.frontCamera.cameraIndex;
		config.frontCamera.cameraIndex= std::clamp(storedIndex, 0, lastCameraIndex);
		clearFrontCameraNeutral(config.frontCamera);
		MIKAN_LOG_INFO("AppConfig::load") << "Front camera index " << storedIndex << " is outside the "
										  << config.cameraCount() << " cameras, moved to "
										  << config.frontCamera.cameraIndex << " and the neutral pose cleared";
	}

	// A front-camera project has no world calibration: its camera is the world. Any
	// stored extrinsics are cleared rather than set to identity, which would
	// still mark the camera calibrated and read camera space as the world.
	if (isFrontCameraProject(config))
	{
		std::string clearedCameras;
		for (int cameraIndex= 0; cameraIndex < (int)config.cameraCount(); ++cameraIndex)
		{
			CameraProfile& profile= config.camera(cameraIndex);
			if (profile.extrinsics.present)
				clearedCameras+= (clearedCameras.empty() ? "" : ", ") + std::to_string(cameraIndex + 1);
			profile.extrinsics= ExtrinsicsConfig();
		}
		const bool bQualityPresent= config.extrinsicsQuality.present;
		config.extrinsicsQuality= ExtrinsicsQualityConfig();
		if (!clearedCameras.empty() || bQualityPresent)
		{
			MIKAN_LOG_INFO("AppConfig::load")
				<< "Front-camera project: cleared the stored extrinsics"
				<< (clearedCameras.empty() ? std::string() : " of camera " + clearedCameras)
				<< (bQualityPresent ? " and the extrinsics quality" : "")
				<< ", since a front-camera project has no world calibration";
		}
	}

	const json& hs= j.value("handScale", json::object());
	config.handScale.present= hs.value("present", false);
	config.handScale.refLengthMeters= hs.value("refLengthMeters", 0.08);

	const json& cb= j.value("charucoBoard", json::object());
	config.charucoBoard.cols= cb.value("cols", 11);
	config.charucoBoard.rows= cb.value("rows", 8);
	config.charucoBoard.squareLengthMM= cb.value("squareMm", 16.0);
	config.charucoBoard.markerLengthMM= cb.value("markerMm", 12.0);

	const std::string intrinsicsPattern=
		j.value("intrinsicsPattern", config.cameras.size() == 1 ? "phone" : "printed");
	config.intrinsicsPattern= intrinsicsPattern == "phone" ? eIntrinsicsPattern::PhoneChessboard
														   : eIntrinsicsPattern::PrintedCharuco;

	const json& tr= j.value("tracking", json::object());
	config.tracking.flipHandedness= tr.value("flipHandedness", true);
	config.tracking.detectorIntervalFrames= tr.value("detectorIntervalFrames", 30);
	config.tracking.palmScoreThresholdRelaxed= tr.value("palmScoreThresholdRelaxed", 0.25f);
	// "directml" is the name an earlier build saved for the GPU provider. It
	// reads as "gpu", which the next save writes.
	config.tracking.onnxEp= tr.value("onnxEp", "gpu");
	if (config.tracking.onnxEp == "directml")
		config.tracking.onnxEp= "gpu";

	const json& os= j.value("osc", json::object());
	config.osc.enabled= os.value("enabled", true);
	config.osc.targetIp= os.value("ip", "127.0.0.1");
	config.osc.port= os.value("vmcPort", 39539);
	config.osc.maxRateHz= os.value("maxRateHz", 60);
	config.osc.minConfidence= os.value("minConfidence", 0.f);
	config.osc.holdOnDropoutMs= os.value("holdOnDropoutMs", 250.f);
	config.osc.vmcHeadOffsetMeters= os.value("vmcHeadOffsetMeters", 0.08f);
	config.osc.vmcFreezeOnLoss= os.value("vmcFreezeOnLoss", true);

	// The chains, once a project has them, take the place of the legacy
	// stream keys above; a field they lack takes the project shape's default
	config.retargetChains= nullptr;
	const json& rt= j.value("retarget", json::object());
	if (rt.is_object() && rt.contains("chains"))
	{
		config.retargetChains= std::make_shared<const RetargetChains>(
			retargetChainsFromJson(rt["chains"], makeDefaultRetargetChains(config.frontCamera.enabled)));
	}
}

std::string AppConfig::toJsonString() const
{
	return toJsonString(retargetChains);
}

std::string AppConfig::toJsonString(const std::shared_ptr<const RetargetChains>& chains) const
{
	json j;
	j["configVersion"]= k_configVersion;

	json camerasJson= json::array();
	for (const CameraProfile& profile : cameras)
		camerasJson.push_back(cameraProfileToJson(profile));
	j["cameras"]= camerasJson;

	j["fusion"]= {
		{"stalenessWindowMs", fusion.stalenessWindowMs},
		{"wristMatchMaxDistM", fusion.wristMatchMaxDistM},
		{"jitterReferenceMm", fusion.jitterReferenceMm},
		{"triangulationMaxResidualPx", fusion.triangulationMaxResidualPx},
		{"residualReferencePx", fusion.residualReferencePx},
		{"estimatorPalmPosSigmaMPerS", fusion.estimatorPalmPosSigmaMPerS},
		{"estimatorPalmRotSigmaRadPerS", fusion.estimatorPalmRotSigmaRadPerS},
		{"estimatorAngleSigmaRadPerS", fusion.estimatorAngleSigmaRadPerS},
		{"estimatorPixelSigmaPx", fusion.estimatorPixelSigmaPx},
		{"estimatorHuberDeltaPx", fusion.estimatorHuberDeltaPx},
		{"estimatorMaxIterations", fusion.estimatorMaxIterations},
		{"estimatorMaxResidualPx", fusion.estimatorMaxResidualPx},
		{"estimatorMaxStepMetersPerS", fusion.estimatorMaxStepMetersPerS},
		{"estimatorJointLimitsEnabled", fusion.estimatorJointLimitsEnabled},
		{"estimatorJointLimitSigmaRad", fusion.estimatorJointLimitSigmaRad},
		{"estimatorMonoDepthAnchorSigmaM", fusion.estimatorMonoDepthAnchorSigmaM},
		{"estimatorAnglePriorWeight", fusion.estimatorAnglePriorWeight},
	};

	j["fusedRestAngles"]= restAnglesToJson(fusedRestAngles);
	j["anglePrior"]= anglePriorToJson(anglePrior);
	j["handSkeleton"]= handSkeletonToJson(handSkeleton);

	j["extrinsicsQuality"]= {
		{"present", extrinsicsQuality.present},
		{"pairCount", extrinsicsQuality.pairCount},
		{"worstPairCameraA", extrinsicsQuality.worstPairCameraA},
		{"worstPairCameraB", extrinsicsQuality.worstPairCameraB},
		{"worstPairSharedCorners", extrinsicsQuality.worstPairSharedCorners},
		{"worstPairReprojectionRmsPx", extrinsicsQuality.worstPairReprojectionRmsPx},
		{"worstPairSpacingErrorMm", extrinsicsQuality.worstPairSpacingErrorMm},
		{"worstPairSpacingScale", extrinsicsQuality.worstPairSpacingScale},
		{"worstPairPlanarityRmsMm", extrinsicsQuality.worstPairPlanarityRmsMm},
	};

	{
		json imuJson= {
			{"enabled", imu.enabled},
			{"visionYawSigma", imu.visionYawSigma},
			{"swapSides", imu.swapSides},
		};
		for (int sideIndex= 0; sideIndex < 2; ++sideIndex)
		{
			if (!imu.mountingPresent[sideIndex])
				continue;
			const glm::quat& q= imu.forearmToSensor[sideIndex];
			imuJson[sideIndex == 0 ? "mountingLeft" : "mountingRight"]= json::array({q.x, q.y, q.z, q.w});
		}
		j["imu"]= imuJson;
	}

	{
		json faceJson= {
			{"enabled", face.enabled},
			{"port", face.port},
			{"phoneAddress", face.phoneAddress},
		};
		if (face.headAnchorPresent)
		{
			const glm::quat& q= face.headAnchor;
			faceJson["headAnchor"]= json::array({q.x, q.y, q.z, q.w});
		}
		j["face"]= faceJson;
	}

	j["blink"]= {
		{"syncEyes", blink.syncEyes},
		{"winkThreshold", blink.winkThreshold},
		{"clarity", blink.clarity},
		{"sensitivity", blink.sensitivity},
	};

	json smoothing= json::object();
	for (int modelIndex= 0; modelIndex < MOUTH_MODEL_COUNT; ++modelIndex)
		smoothing[mouthModelName((eMouthModel)modelIndex)]= audio.smoothingMs[(size_t)modelIndex];
	j["audio"]= {
		{"enabled", audio.enabled},
		{"deviceName", audio.deviceName},
		{"gainDb", audio.gainDb},
		{"gateDbfs", audio.gateDbfs},
		{"model", mouthModelName(audio.model)},
		{"profilePath", audio.profilePath},
		{"smoothingMs", smoothing},
		{"ovrSmoothing", audio.ovrSmoothing},
	};

	j["body"]= {
		{"forearmLengthMeters", body.forearmLengthMeters},
		{"upperArmLengthMeters", body.upperArmLengthMeters},
		{"deriveUpperArmFromShoulderWidth", body.bDeriveUpperArmFromShoulderWidth},
		{"upperArmPerShoulderWidth", body.upperArmPerShoulderWidth},
		{"shoulderWidthMeters", body.shoulderWidthMeters},
		{"headWidthMeters", body.headWidthMeters},
		{"noseForwardMeters", body.noseForwardMeters},
		{"elbowSeedPerUpperArm",
		 json::array({
			 json::array({body.elbowSeedPerUpperArm[0].x, body.elbowSeedPerUpperArm[0].y, body.elbowSeedPerUpperArm[0].z}),
			 json::array({body.elbowSeedPerUpperArm[1].x, body.elbowSeedPerUpperArm[1].y, body.elbowSeedPerUpperArm[1].z}),
		 })},
	};

	j["recording"]= {
		{"recordRawFrames", recording.recordRawFrames},
		{"jpegQuality", recording.jpegQuality},
	};

	j["avatar"]= {
		{"modelPath", avatar.modelPath},
		{"showInScene", avatar.showInScene},
		{"followShoulders", avatar.followShoulders},
		{"rootPosition", json::array({avatar.rootPositionWorld.x, avatar.rootPositionWorld.y, avatar.rootPositionWorld.z})},
		{"rootYawDegrees", avatar.rootYawDegrees},
		{"customPose", avatar.customPoseId},
	};

	{
		json frontCameraJson= {
			{"enabled", frontCamera.enabled},
			{"cameraIndex", frontCamera.cameraIndex},
			{"cameraTiltDegrees", frontCamera.cameraTiltDegrees},
			{"nearPlaneReachFraction", frontCamera.nearPlaneReachFraction},
			{"farPlaneReachFraction", frontCamera.farPlaneReachFraction},
			{"neutralPresent", frontCamera.neutralPresent},
		};
		if (frontCamera.neutralPresent)
		{
			frontCameraJson["neutralTorso"]= quatToJson(frontCamera.neutralTorso);
			frontCameraJson["neutralShoulderMidpoint"]= vec3ToJson(frontCamera.neutralShoulderMidpoint);
			frontCameraJson["neutralHead"]= quatToJson(frontCamera.neutralHead);
			if (frontCamera.neutralFacePresent)
				frontCameraJson["neutralFace"]= faceRatiosToJson(frontCamera.neutralFace);
		}
		j["frontCamera"]= frontCameraJson;
	}

	j["handScale"]= {
		{"present", handScale.present},
		{"refLengthMeters", handScale.refLengthMeters},
	};

	j["charucoBoard"]= {
		{"cols", charucoBoard.cols},
		{"rows", charucoBoard.rows},
		{"squareMm", charucoBoard.squareLengthMM},
		{"markerMm", charucoBoard.markerLengthMM},
	};
	j["intrinsicsPattern"]= intrinsicsPattern == eIntrinsicsPattern::PhoneChessboard ? "phone" : "printed";

	j["tracking"]= {
		{"flipHandedness", tracking.flipHandedness},
		{"detectorIntervalFrames", tracking.detectorIntervalFrames},
		{"palmScoreThresholdRelaxed", tracking.palmScoreThresholdRelaxed},
		{"onnxEp", tracking.onnxEp},
	};

	j["osc"]= {
		{"enabled", osc.enabled},
		{"ip", osc.targetIp},
		{"vmcPort", osc.port},
		{"maxRateHz", osc.maxRateHz},
		{"minConfidence", osc.minConfidence},
		{"vmcHeadOffsetMeters", osc.vmcHeadOffsetMeters},
	};
	// The chains replace the legacy loss keys; without them the legacy keys
	// are what a project's chains migrate from
	if (chains != nullptr)
	{
		j["retarget"]= {{"chains", retargetChainsToJson(*chains)}};
	}
	else
	{
		j["osc"]["holdOnDropoutMs"]= osc.holdOnDropoutMs;
		j["osc"]["vmcFreezeOnLoss"]= osc.vmcFreezeOnLoss;
	}

	return j.dump(2);
}

bool AppConfig::save() const
{
	if (m_projectFilePath.empty())
	{
		MIKAN_LOG_ERROR("AppConfig::save") << "No project file path set, nothing saved";
		return false;
	}

	std::ofstream file(m_projectFilePath);
	if (!file.is_open())
	{
		MIKAN_LOG_ERROR("AppConfig::save") << "Failed to open " << m_projectFilePath << " for writing";
		return false;
	}

	file << toJsonString();
	return true;
}

void AppConfig::updateAutoSave(float deltaSeconds)
{
	if (!m_bDirty)
		return;

	m_secondsSinceDirty+= deltaSeconds;
	if (m_secondsSinceDirty >= k_autoSaveCooldownSeconds)
	{
		save();
		m_bDirty= false;
		m_secondsSinceDirty= 0.f;
	}
}
