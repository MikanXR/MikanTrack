#include "TestCommon.h"

#include <functional>
#include <set>

#include "PipelineModel.h"

// The pipeline model: the layout per project shape, the stage ids' text
// form, and the status rules over hand-built inputs. The last cases walk a
// grid of faults over every project shape and require that every status text
// the string table carries is reached by some input and that every text the
// rules return is in the table, so a rule and its string cannot drift apart.

namespace
{
using S= ePipelineStage;
using Inputs= PipelineStatusInputs;

const char* kTag= "test-pipeline-model";

PipelineStageId id(S stage, int cameraIndex= -1)
{
	PipelineStageId out;
	out.stage= stage;
	out.cameraIndex= cameraIndex;
	return out;
}

// Everything present, calibrated and tracking
Inputs makeHealthy(bool bFrontCameraMode, int cameraCount, bool bImu, int bodyCamera)
{
	Inputs in;
	in.bFrontCameraMode= bFrontCameraMode;
	in.cameraCount= cameraCount;
	in.path= bFrontCameraMode ? Inputs::ePath::FrontCamera : Inputs::ePath::Fused;
	for (int cameraIndex= 0; cameraIndex < cameraCount; ++cameraIndex)
	{
		Inputs::Camera& camera= in.cameras[cameraIndex];
		camera.bDeviceOpen= true;
		camera.bStreaming= true;
		camera.captureFps= 30.f;
		camera.bHandPipelineReady= true;
		camera.bIntrinsics= true;
		camera.bExtrinsics= !bFrontCameraMode;
		camera.handsTracked= 2;
		if (cameraIndex == bodyCamera)
		{
			camera.bBodyEnabled= true;
			camera.bBodyModelLoaded= true;
			camera.bBodyValid= true;
			camera.bodyConfidence= 0.85f;
			camera.bBodyHasDepth= bFrontCameraMode;
		}
	}
	for (int sideIndex= 0; sideIndex < 2; ++sideIndex)
	{
		Inputs::Hand& hand= in.hands[sideIndex];
		hand.bTracked= true;
		hand.bWorldPose= !bFrontCameraMode;
		hand.confidence= 0.9f;
		hand.dominantCamera= sideIndex % std::max(cameraCount, 1);
		hand.bForearmPose= !bFrontCameraMode && (bImu || bodyCamera >= 0);
		hand.forearmConfidence= 0.8f;
		hand.bShoulder= !bFrontCameraMode && bodyCamera >= 0;
		in.bArmPlaced[sideIndex]= true;

		Inputs::Imu& imu= in.imu[sideIndex];
		imu.bConnected= bImu;
		imu.bStreaming= bImu;
		imu.bCalibrated= bImu;
		imu.bOrientationValid= bImu;
		imu.sampleRateHz= bImu ? 200.f : 0.f;

		Inputs::FrontCameraArm& arm= in.frontCameraArms[sideIndex];
		arm.bChain= bFrontCameraMode;
		arm.bHandSeen= bFrontCameraMode;
		arm.bElbowSeen= bFrontCameraMode;
		arm.bHandMeasured= bFrontCameraMode;
	}
	in.bHeadValid= bodyCamera >= 0;
	in.bImuEnabled= bImu;
	in.bFrontCameraIntrinsics= bFrontCameraMode;
	in.bFrontCameraNeutral= bFrontCameraMode;
	in.bFrontCameraTorso= bFrontCameraMode;
	in.frontCameraShoulderDepthMeters= 0.62f;
	in.bAvatarLoaded= true;
	in.avatarMappedBoneCount= 52;
	in.bAvatarFollowShoulders= true;
	in.bOscEnabled= true;
	in.bOscRunning= true;
	in.oscSendRateHz= 60.f;
	in.oscMinConfidence= 0.3f;
	in.oscPort= 39539;
	in.bFaceEnabled= true;
	in.bFaceBound= true;
	in.bFaceStreaming= true;
	in.bFaceTracked= true;
	in.faceDatagramsPerSecond= 60.f;
	// The webcam face is the front camera's
	in.bWebcamPresent= in.bFrontCameraMode;
	in.bWebcamTracked= in.bFrontCameraMode;
	in.bWebcamNeutral= in.bFrontCameraMode;
	in.bBlinkSettled= in.bFrontCameraMode;
	in.bAudioEnabled= true;
	in.bAudioDeviceOpen= true;
	in.bAudioBackendReady= true;
	in.bAudioGateOpen= true;
	in.audioLevelDbfs= -20.f;
	in.profileTargetCount= 52;
	return in;
}

eStageState stateOf(const Inputs& in, const PipelineStageId& stage)
{
	return PipelineModel::computeStatus(in, stage).state;
}

std::string valueOf(const Inputs& in, const PipelineStageId& stage)
{
	return PipelineModel::computeStatus(in, stage).value.key;
}

std::string reasonOf(const Inputs& in, const PipelineStageId& stage)
{
	return PipelineModel::computeStatus(in, stage).reason.key;
}

// One fault applied to a healthy project
struct Fault
{
	const char* name;
	std::function<void(Inputs&)> apply;
};

std::vector<Fault> makeFaults()
{
	return {
		{"none", [](Inputs&) {}},
		{"no cameras", [](Inputs& in) { in.cameraCount= 0; }},
		{"camera device closed", [](Inputs& in) { in.cameras[0].bDeviceOpen= false; }},
		{"camera stream stopped", [](Inputs& in) { in.cameras[0].bStreaming= false; }},
		{"camera stream failed", [](Inputs& in) {
			 in.cameras[0].bStreaming= false;
			 in.cameras[0].bStreamFailed= true;
		 }},
		{"tracking paused", [](Inputs& in) { in.cameras[0].bTrackingPaused= true; }},
		{"hand pipeline failed", [](Inputs& in) { in.cameras[0].bHandPipelineReady= false; }},
		{"no intrinsics", [](Inputs& in) {
			 in.cameras[0].bIntrinsics= false;
			 in.bFrontCameraIntrinsics= false;
		 }},
		{"one camera without extrinsics", [](Inputs& in) { in.cameras[0].bExtrinsics= false; }},
		{"no extrinsics", [](Inputs& in) {
			 for (Inputs::Camera& camera : in.cameras)
				 camera.bExtrinsics= false;
			 if (!in.bFrontCameraMode)
				 in.path= Inputs::ePath::Passthrough;
		 }},
		{"body camera without extrinsics", [](Inputs& in) {
			 for (Inputs::Camera& camera : in.cameras)
			 {
				 if (camera.bBodyEnabled)
					 camera.bExtrinsics= false;
			 }
		 }},
		{"body model missing", [](Inputs& in) {
			 for (Inputs::Camera& camera : in.cameras)
				 camera.bBodyModelLoaded= false;
		 }},
		{"nobody in view", [](Inputs& in) {
			 for (Inputs::Camera& camera : in.cameras)
			 {
				 camera.bBodyValid= false;
				 camera.handsTracked= 0;
			 }
			 for (Inputs::Hand& hand : in.hands)
			 {
				 hand.bTracked= false;
				 hand.bShoulder= false;
			 }
			 in.bHeadValid= false;
			 in.bFrontCameraTorso= false;
			 for (Inputs::FrontCameraArm& arm : in.frontCameraArms)
				 arm= Inputs::FrontCameraArm();
			 in.bArmPlaced[0]= in.bArmPlaced[1]= false;
		 }},
		{"one hand lost", [](Inputs& in) {
			 in.hands[0].bTracked= false;
			 in.frontCameraArms[0].bChain= false;
			 in.frontCameraArms[0].bResting= true;
			 in.frontCameraArms[0].restBlend= 0.4f;
		 }},
		{"both arms at rest", [](Inputs& in) {
			 for (Inputs::FrontCameraArm& arm : in.frontCameraArms)
			 {
				 arm.bChain= false;
				 arm.bResting= true;
				 arm.restBlend= 1.f;
			 }
		 }},
		{"no camera frames", [](Inputs& in) { in.path= Inputs::ePath::Idle; }},
		{"forearm too short", [](Inputs& in) { in.bodyForearmNeededMeters= 0.25f; }},
		{"imu disconnected", [](Inputs& in) { in.imu[0].bConnected= in.imu[1].bConnected= false; }},
		{"one imu disconnected", [](Inputs& in) { in.imu[1].bConnected= false; }},
		{"imu uncalibrated", [](Inputs& in) { in.imu[0].bCalibrated= false; }},
		{"imu silent", [](Inputs& in) { in.imu[0].bStreaming= false; }},
		{"imu converging", [](Inputs& in) { in.imu[1].bOrientationValid= false; }},
		{"imu access refused", [](Inputs& in) {
			 in.imu[1].bConnected= in.imu[1].bStreaming= false;
			 in.imuRefusedDeviceNames= {"Joy-Con (R)"};
		 }},
		{"replay", [](Inputs& in) { in.bReplay= true; }},
		{"replay of a take with no stage state", [](Inputs& in) {
			 in.bReplay= true;
			 in.bStageStateRecorded= false;
		 }},
		{"no neutral", [](Inputs& in) { in.bFrontCameraNeutral= false; }},
		{"no neutral, nobody in view", [](Inputs& in) {
			 in.bFrontCameraNeutral= false;
			 in.bFrontCameraTorso= false;
		 }},
		{"swapped hand labels", [](Inputs& in) { in.bFrontCameraHandednessSwapped= true; }},
		{"nominal lens", [](Inputs& in) { in.bFrontCameraIntrinsicsNominal= true; }},
		{"no avatar", [](Inputs& in) { in.bAvatarLoaded= false; }},
		{"bone map problem", [](Inputs& in) { in.avatarMappingProblemCount= 2; }},
		{"follow shoulders off", [](Inputs& in) { in.bAvatarFollowShoulders= false; }},
		{"osc disabled", [](Inputs& in) { in.bOscEnabled= false; }},
		{"osc socket closed", [](Inputs& in) { in.bOscRunning= false; }},
		{"face and mouth off", [](Inputs& in) { in.bFaceEnabled= in.bAudioEnabled= false; }},
		{"phone off", [](Inputs& in) { in.bFaceEnabled= false; }},
		{"mic off", [](Inputs& in) { in.bAudioEnabled= false; }},
		{"phone port busy", [](Inputs& in) { in.bFaceBound= false; }},
		{"phone waiting, mic off", [](Inputs& in) {
			 in.bFaceStreaming= false;
			 in.bAudioEnabled= false;
		 }},
		{"phone sees no face", [](Inputs& in) { in.bFaceTracked= false; }},
		{"webcam waiting", [](Inputs& in) { in.bWebcamPresent= in.bWebcamTracked= false; }},
		{"webcam sees no face", [](Inputs& in) { in.bWebcamTracked= false; }},
		{"webcam has no face neutral", [](Inputs& in) { in.bWebcamNeutral= false; }},
		{"blink baselines settling", [](Inputs& in) { in.bBlinkSettled= false; }},
		{"mic device closed", [](Inputs& in) { in.bAudioDeviceOpen= false; }},
		{"mic model unavailable", [](Inputs& in) { in.bAudioBackendReady= false; }},
		{"mic gated", [](Inputs& in) { in.bAudioGateOpen= false; }},
		{"profile problems", [](Inputs& in) { in.profileProblemCount= 2; }},
		{"custom profile", [](Inputs& in) { in.bProfileAuto= false; }},
	};
}

struct Shape
{
	const char* name;
	bool bFrontCameraMode;
	int cameraCount;
	bool bImu;
	int bodyCamera;
};

const Shape k_shapes[]= {
	{"tri-camera, body, IMU", false, 3, true, 2},
	{"dual, no body, no IMU", false, 2, false, -1},
	{"single desk camera", false, 1, false, 0},
	{"front-camera", true, 1, false, 0},
	// The second camera runs no body pose: the project's mode decides
	{"front-camera, two cameras", true, 2, false, 0},
};
} // namespace

static int runPipelineModelTest(const TestArgs&)
{
	int failures= 0;
	auto check= [&](bool bCondition, const std::string& name) {
		if (bCondition)
		{
			MIKAN_LOG_INFO(kTag) << "PASS " << name;
		}
		else
		{
			MIKAN_LOG_ERROR(kTag) << "FAIL " << name;
			failures++;
		}
	};

	// (a) Layout: the top row per shape, the side stage, the lanes
	{
		const std::vector<PipelineStageId> multi= PipelineModel::getTopRow(false);
		const std::vector<PipelineStageId> frontCamera= PipelineModel::getTopRow(true);
		check(multi.size() == 7 && multi.front() == id(S::Capture) && multi[1] == id(S::Fusion) &&
				  multi[2] == id(S::Imu) && multi[3] == id(S::BodySolver) && multi[4] == id(S::SourcePose) &&
				  multi[5] == id(S::Retarget) && multi.back() == id(S::Output),
			  "(a) multi-camera top row");
		check(frontCamera.size() == 5 && frontCamera[1] == id(S::FrontCameraSolver) &&
				  frontCamera[2] == id(S::SourcePose),
			  "(a) front-camera top row puts one solver where fusion, IMU and body solver were");
		check(PipelineModel::getSideStage() == id(S::Face), "(a) face is the side stage");

		const auto captureLanes= PipelineModel::getSubStageLanes(id(S::Capture), false, 3);
		check(captureLanes.size() == 3 && captureLanes[2].size() == 5 && captureLanes[2][0] == id(S::Camera, 2) &&
				  captureLanes[2][4] == id(S::Lift, 2),
			  "(a) capture opens one lane per camera");
		check(PipelineModel::getSubStageLanes(id(S::HandModels, 1), false, 3).size() == 3,
			  "(a) a sub-stage opens its top-level stage's lanes");
		check(PipelineModel::getSubStageLanes(id(S::FrontCameraSolver), true, 1).front().size() == 5 &&
				  PipelineModel::getSubStageLanes(id(S::Face), false, 1).front().size() == 5 &&
				  PipelineModel::getSubStageLanes(id(S::Output), false, 1).front().size() == 2 &&
				  PipelineModel::getSubStageLanes(id(S::Fusion), false, 3).empty(),
			  "(a) lanes of the front-camera solver, face, output, and none for fusion");
		const auto multiRetarget= PipelineModel::getSubStageLanes(id(S::Retarget), false, 3);
		const auto frontCameraRetarget= PipelineModel::getSubStageLanes(id(S::Chains), true, 1);
		check(multiRetarget.size() == 1 && multiRetarget[0].size() == 3 && multiRetarget[0][0] == id(S::VrmModel) &&
				  multiRetarget[0][1] == id(S::Placement) && multiRetarget[0][2] == id(S::Chains),
			  "(a) the multi-camera retarget lane: the model, the placement, the chains");
		check(frontCameraRetarget.size() == 1 && frontCameraRetarget[0].size() == 2 &&
				  frontCameraRetarget[0][0] == id(S::VrmModel) && frontCameraRetarget[0][1] == id(S::Chains),
			  "(a) the front-camera retarget lane has no placement");
		check(PipelineModel::getAllStages(false, 3).size() == 33 && PipelineModel::getAllStages(true, 1).size() == 25,
			  "(a) stage counts: 33 for three cameras, 25 for front-camera");
		check(PipelineModel::getTopLevel(id(S::Lift, 1)) == id(S::Capture) &&
				  PipelineModel::getTopLevel(id(S::Palm)) == id(S::FrontCameraSolver) &&
				  PipelineModel::getTopLevel(id(S::Placement)) == id(S::Retarget) &&
				  PipelineModel::getTopLevel(id(S::Fusion)) == id(S::Fusion),
			  "(a) top-level stage of a sub-stage");
	}

	// (b) Text ids round trip, and malformed ones are refused
	{
		bool bRoundTrip= true;
		std::set<std::string> seen;
		for (const bool bFrontCameraMode : {false, true})
		{
			for (const PipelineStageId& stage : PipelineModel::getAllStages(bFrontCameraMode, 3))
			{
				const std::string text= PipelineModel::toString(stage);
				PipelineStageId parsed;
				bRoundTrip&= PipelineModel::fromString(text, parsed) && parsed == stage;
				seen.insert(text);
			}
		}
		check(bRoundTrip, "(b) every stage id survives toString and fromString");
		check(seen.count("capture.cam2.hands") == 1 && seen.count("front.arm") == 1 && seen.count("source") == 1 &&
				  seen.count("face.mic") == 1 && seen.count("body") == 1 && seen.count("capture.cam0.body") == 1 &&
				  seen.count("retarget.model") == 1 && seen.count("retarget.placement") == 1 &&
				  seen.count("retarget.chains") == 1,
			  "(b) the ids read as documented");
		PipelineStageId parsed;
		check(!PipelineModel::fromString("", parsed) && !PipelineModel::fromString("nope", parsed) &&
				  !PipelineModel::fromString("capture.cam", parsed) && !PipelineModel::fromString("capture.camx", parsed) &&
				  !PipelineModel::fromString("capture.cam0.nope", parsed) && !PipelineModel::fromString("capture.cam0x", parsed),
			  "(b) malformed ids are refused");
	}

	// (c) A healthy project runs everywhere it has a stage
	{
		const Inputs tri= makeHealthy(false, 3, true, 2);
		bool bAllRunning= true;
		for (const PipelineStageId& stage : PipelineModel::getAllStages(false, 3))
		{
			const eStageState state= stateOf(tri, stage);
			// The overhead cameras run no body model
			const bool bOverheadBody= stage.stage == S::BodyModel && stage.cameraIndex != 2;
			// The webcam face and its blinks are a front-camera project's
			const bool bInactive= bOverheadBody || stage.stage == S::Webcam || stage.stage == S::Blink;
			bAllRunning&= bInactive ? state == eStageState::Inactive : state == eStageState::Running;
		}
		check(bAllRunning,
			  "(c) tri-camera: every stage runs, the overhead cameras' body model, the webcam face and the blinks inactive");

		const Inputs frontCamera= makeHealthy(true, 1, false, 0);
		bool bFrontCameraRunning= true;
		for (const PipelineStageId& stage : PipelineModel::getAllStages(true, 1))
			bFrontCameraRunning&= stateOf(frontCamera, stage) == eStageState::Running;
		check(bFrontCameraRunning, "(c) front-camera: every stage runs");
		check(reasonOf(frontCamera, id(S::Lift, 0)) == "pipeline.whyFrontCameraNoWorld",
			  "(c) front-camera: the lift says it stays in camera space");

		const Inputs dual= makeHealthy(false, 2, false, -1);
		check(stateOf(dual, id(S::Imu)) == eStageState::Inactive &&
				  stateOf(dual, id(S::BodySolver)) == eStageState::Inactive &&
				  stateOf(dual, id(S::Fusion)) == eStageState::Running,
			  "(c) dual: IMU and body solver inactive, fusion running");

		Inputs shortForearm= makeHealthy(false, 3, true, 2);
		shortForearm.bodyForearmNeededMeters= 0.25f;
		check(stateOf(shortForearm, id(S::BodySolver)) == eStageState::Degraded &&
				  valueOf(shortForearm, id(S::BodySolver)) == "pipeline.valForearmShort" &&
				  reasonOf(shortForearm, id(S::BodySolver)) == "pipeline.whyBodyForearmShortFmt",
			  "(c) tri: an elbow out of the forearm's reach degrades the body solver, naming the length");
	}

	// (d) No extrinsics: the fault shows from capture to output, with the
	// reason on the stage that names the fix
	{
		Inputs in= makeHealthy(false, 3, true, 2);
		for (Inputs::Camera& camera : in.cameras)
			camera.bExtrinsics= false;
		in.path= Inputs::ePath::Passthrough;
		check(stateOf(in, id(S::Capture)) == eStageState::Degraded &&
				  stateOf(in, id(S::Lift, 0)) == eStageState::NotConfigured &&
				  stateOf(in, id(S::Fusion)) == eStageState::NotConfigured &&
				  valueOf(in, id(S::Fusion)) == "pipeline.valPassthrough" &&
				  reasonOf(in, id(S::Fusion)) == "pipeline.whyFusionPassthrough",
			  "(d) no extrinsics: capture degraded, lift and fusion not configured, fusion names the passthrough");
		check(stateOf(in, id(S::Imu)) == eStageState::Degraded && stateOf(in, id(S::BodySolver)) == eStageState::Inactive &&
				  stateOf(in, id(S::SourcePose)) == eStageState::Degraded &&
				  stateOf(in, id(S::Retarget)) == eStageState::Inactive &&
				  stateOf(in, id(S::Output)) == eStageState::Degraded &&
				  stateOf(in, id(S::Face)) == eStageState::Running,
			  "(d) no extrinsics: IMU, body solver, source pose, retarget and output follow, face unaffected");
	}

	// (e) A fault names its camera, and a hand out of view is not a fault
	{
		Inputs in= makeHealthy(false, 3, true, 2);
		in.cameras[1].bStreaming= false;
		const StageStatus capture= PipelineModel::computeStatus(in, id(S::Capture));
		check(capture.state == eStageState::NotConfigured && capture.reason.key == "pipeline.whyCameraNotStreamingFmt" &&
				  capture.reason.args[0] == 2.0 && capture.value.args[0] == 2.0 && capture.value.args[1] == 3.0,
			  "(e) a stopped camera: capture names camera 2 and counts 2 of 3 streaming");
		check(reasonOf(in, id(S::Camera, 1)) == "pipeline.whyStreamStoppedFmt",
			  "(e) a stopped camera's own stage says the stream is stopped");

		in.cameras[1].bStreamFailed= true;
		const StageStatus failed= PipelineModel::computeStatus(in, id(S::Camera, 1));
		check(failed.state == eStageState::NotConfigured && failed.value.key == "pipeline.valStreamFailed" &&
				  failed.reason.key == "pipeline.whyStreamFailedFmt" && failed.reason.args[0] == 2.0,
			  "(e) a failed stream reads apart from a stopped one and names camera 2");

		Inputs away= makeHealthy(false, 3, true, 2);
		away.hands[0].bTracked= away.hands[1].bTracked= false;
		check(stateOf(away, id(S::Fusion)) == eStageState::Running && valueOf(away, id(S::Fusion)) == "pipeline.valNoHands",
			  "(e) no hands in view: fusion still runs and says so");
	}

	// (f) The avatar and the front-camera solver's needs
	{
		Inputs multi= makeHealthy(false, 2, false, -1);
		multi.bAvatarLoaded= false;
		check(stateOf(multi, id(S::Retarget)) == eStageState::NotConfigured &&
				  reasonOf(multi, id(S::Retarget)) == "pipeline.whyRetargetNoAvatar" &&
				  stateOf(multi, id(S::Output)) == eStageState::Running,
			  "(f) multi-camera with no avatar: retarget not configured, output still runs");

		Inputs frontCamera= makeHealthy(true, 1, false, 0);
		frontCamera.bAvatarLoaded= false;
		check(stateOf(frontCamera, id(S::FrontCameraSolver)) == eStageState::NotConfigured &&
				  stateOf(frontCamera, id(S::ArmChain)) == eStageState::NotConfigured &&
				  reasonOf(frontCamera, id(S::Retarget)) == "pipeline.whyFrontCameraNoAvatar",
			  "(f) front-camera with no avatar: the solver and its sub-stages are not configured");

		Inputs noNeutral= makeHealthy(true, 1, false, 0);
		noNeutral.bFrontCameraNeutral= false;
		check(stateOf(noNeutral, id(S::FrontCameraSolver)) == eStageState::Degraded &&
				  stateOf(noNeutral, id(S::Torso)) == eStageState::Degraded &&
				  stateOf(noNeutral, id(S::ArmChain)) == eStageState::Running,
			  "(f) front-camera with no neutral: the solver and the torso degraded, the arm chain running");

		Inputs swapped= makeHealthy(true, 1, false, 0);
		swapped.bFrontCameraHandednessSwapped= true;
		check(stateOf(swapped, id(S::FrontCameraSolver)) == eStageState::Degraded &&
				  stateOf(swapped, id(S::Filters)) == eStageState::Degraded &&
				  valueOf(swapped, id(S::Filters)) == "pipeline.valHandednessSwapped" &&
				  reasonOf(swapped, id(S::Filters)) == "pipeline.whyFrontCameraHandednessSwapped" &&
				  stateOf(swapped, id(S::Torso)) == eStageState::Running,
			  "(f) front-camera with swapped hand labels: the solver and its filters degraded, naming the swap");

		Inputs nominal= makeHealthy(true, 1, false, 0);
		nominal.bFrontCameraIntrinsicsNominal= true;
		check(stateOf(nominal, id(S::FrontCameraSolver)) == eStageState::Running &&
				  reasonOf(nominal, id(S::FrontCameraSolver)) == "pipeline.whyFrontCameraNominalIntrinsics",
			  "(f) front-camera on a nominal lens: the solver runs and notes the lens");
	}

	// (f1) The retarget lane: each box's own state, and the model's problem
	// on the top row
	{
		const Inputs tri= makeHealthy(false, 3, true, 2);
		const StageStatus model= PipelineModel::computeStatus(tri, id(S::VrmModel));
		check(model.state == eStageState::Running && model.value.key == "pipeline.valBonesFmt" &&
				  model.value.args[0] == 52.0,
			  "(f1) a clean model runs and counts its mapped bones");
		check(valueOf(tri, id(S::Placement)) == "pipeline.valFollowingShoulders" &&
				  valueOf(tri, id(S::Chains)) == "pipeline.valArmsPlacedFmt" &&
				  valueOf(tri, id(S::Chains)) == valueOf(tri, id(S::Retarget)),
			  "(f1) both shoulders measured: the placement follows them, the chains count the placed arms");

		Inputs oneShoulder= tri;
		oneShoulder.hands[1].bShoulder= false;
		Inputs followOff= tri;
		followOff.bAvatarFollowShoulders= false;
		check(valueOf(oneShoulder, id(S::Placement)) == "pipeline.valFixedRoot" &&
				  valueOf(followOff, id(S::Placement)) == "pipeline.valFixedRoot" &&
				  stateOf(followOff, id(S::Placement)) == eStageState::Running,
			  "(f1) one shoulder, or follow off: the placement stands at the fixed root");

		Inputs problem= tri;
		problem.avatarMappingProblemCount= 2;
		const StageStatus problemModel= PipelineModel::computeStatus(problem, id(S::VrmModel));
		const StageStatus problemTop= PipelineModel::computeStatus(problem, id(S::Retarget));
		check(problemModel.state == eStageState::Degraded && problemModel.value.key == "pipeline.valMappingProblemsFmt" &&
				  problemModel.value.args[0] == 2.0 && problemModel.reason.key == "pipeline.whyMappingProblems",
			  "(f1) a bone map problem: the model degraded with the count");
		check(problemTop.state == eStageState::Degraded && problemTop.value.key == "pipeline.valArmsPlacedFmt" &&
				  problemTop.reason.key == "pipeline.whyMappingProblems" &&
				  stateOf(problem, id(S::Chains)) == eStageState::Running &&
				  stateOf(problem, id(S::Placement)) == eStageState::Running,
			  "(f1) a bone map problem: retarget degraded with its arm count, the placement and chains running");

		Inputs noAvatar= tri;
		noAvatar.bAvatarLoaded= false;
		noAvatar.avatarMappedBoneCount= 0;
		check(stateOf(noAvatar, id(S::VrmModel)) == eStageState::NotConfigured &&
				  reasonOf(noAvatar, id(S::VrmModel)) == "pipeline.whyRetargetNoAvatar" &&
				  stateOf(noAvatar, id(S::Placement)) == eStageState::Inactive &&
				  reasonOf(noAvatar, id(S::Placement)) == "pipeline.whyPlacementNoAvatar" &&
				  stateOf(noAvatar, id(S::Chains)) == eStageState::Running &&
				  valueOf(noAvatar, id(S::Chains)) == "pipeline.valLossRulesOnly",
			  "(f1) no avatar: the model not configured, the placement inactive, the chains run their loss rules");

		Inputs noWorld= tri;
		for (Inputs::Camera& camera : noWorld.cameras)
			camera.bExtrinsics= false;
		noWorld.path= Inputs::ePath::Passthrough;
		noWorld.avatarMappingProblemCount= 2;
		check(stateOf(noWorld, id(S::VrmModel)) == eStageState::Degraded &&
				  stateOf(noWorld, id(S::Placement)) == eStageState::Inactive &&
				  stateOf(noWorld, id(S::Chains)) == eStageState::Inactive &&
				  stateOf(noWorld, id(S::Retarget)) == eStageState::Inactive,
			  "(f1) nothing to pose: the placement, chains and retarget inactive, the model still reports its map");

		Inputs frontCamera= makeHealthy(true, 1, false, 0);
		frontCamera.bAvatarLoaded= false;
		check(reasonOf(frontCamera, id(S::VrmModel)) == "pipeline.whyFrontCameraNoAvatar",
			  "(f1) front-camera with no avatar: the model gives the front-camera reason");
	}

	// (f2) A replayed frame from a take with no stage state: the stages that
	// are nothing but that state say so, the rest read from the frame
	{
		Inputs in= makeHealthy(false, 3, true, 2);
		in.bReplay= true;
		in.bStageStateRecorded= false;
		check(valueOf(in, id(S::Imu)) == "pipeline.valNotRecorded" && stateOf(in, id(S::Imu)) == eStageState::Inactive &&
				  valueOf(in, id(S::Output)) == "pipeline.valNotRecorded" &&
				  valueOf(in, id(S::VmcStream)) == "pipeline.valNotRecorded" &&
				  valueOf(in, id(S::Phone)) == "pipeline.valNotRecorded" &&
				  valueOf(in, id(S::Microphone)) == "pipeline.valNotRecorded" &&
				  valueOf(in, id(S::Face)) == "pipeline.valNotRecorded",
			  "(f2) unrecorded replay: IMU, output, phone, microphone and face say not recorded");
		check(stateOf(in, id(S::Capture)) == eStageState::Running && stateOf(in, id(S::Fusion)) == eStageState::Running &&
				  stateOf(in, id(S::DeliveryRules)) == eStageState::Running &&
				  stateOf(in, id(S::Retarget)) == eStageState::Running,
			  "(f2) unrecorded replay: capture, fusion, delivery rules and retarget read from the frame and the config");

		Inputs recorded= makeHealthy(false, 3, true, 2);
		recorded.bReplay= true;
		check(stateOf(recorded, id(S::Imu)) == eStageState::Running &&
				  reasonOf(recorded, id(S::Imu)) == "pipeline.whyImuReplay" &&
				  stateOf(recorded, id(S::Output)) == eStageState::Running,
			  "(f2) recorded replay: the IMU runs with the replay note, the output runs");
	}

	// (f3) A controller present that this user may not open: the IMU stage
	// names it ahead of the missing wrist it would otherwise report
	{
		Inputs noDevice= makeHealthy(false, 3, true, 2);
		for (Inputs::Imu& imu : noDevice.imu)
			imu= Inputs::Imu();
		const std::string unrefusedReason= reasonOf(noDevice, id(S::Imu));
		noDevice.imuRefusedDeviceNames= {"Joy-Con (L)"};
		const StageStatus noDeviceStatus= PipelineModel::computeStatus(noDevice, id(S::Imu));
		MIKAN_LOG_INFO(kTag) << "(f3) refused, no device: " << noDeviceStatus.value.key << " | "
							 << noDeviceStatus.reason.key << " [" << noDeviceStatus.reason.name << "]";
		check(unrefusedReason == "pipeline.whyImuNotConnected" && noDeviceStatus.state == eStageState::NotConfigured &&
				  noDeviceStatus.value.key == "pipeline.valNoAccess" &&
				  noDeviceStatus.reason.key == "pipeline.whyImuAccessRefusedFmt" &&
				  noDeviceStatus.reason.name == "Joy-Con (L)",
			  "(f3) refused with no device: not configured, naming the refused controller over no controller");

		Inputs oneStreaming= makeHealthy(false, 3, true, 2);
		oneStreaming.imu[1]= Inputs::Imu();
		const StageStatus oneStreamingBefore= PipelineModel::computeStatus(oneStreaming, id(S::Imu));
		oneStreaming.imuRefusedDeviceNames= {"Joy-Con (R)"};
		const StageStatus oneStreamingStatus= PipelineModel::computeStatus(oneStreaming, id(S::Imu));
		MIKAN_LOG_INFO(kTag) << "(f3) refused, one streaming: " << oneStreamingStatus.value.key << " | "
							 << oneStreamingStatus.reason.key << " [" << oneStreamingStatus.reason.name << "]";
		check(oneStreamingBefore.state == eStageState::Degraded &&
				  oneStreamingBefore.reason.key == "pipeline.whyImuOneMissing" &&
				  oneStreamingStatus.state == eStageState::NotConfigured &&
				  oneStreamingStatus.reason.key == "pipeline.whyImuAccessRefusedFmt" &&
				  oneStreamingStatus.reason.name == "Joy-Con (R)",
			  "(f3) refused with one controller streaming: not configured, naming the refused one over one missing");

		const Inputs noneRefused= makeHealthy(false, 3, true, 2);
		const StageStatus noneRefusedStatus= PipelineModel::computeStatus(noneRefused, id(S::Imu));
		MIKAN_LOG_INFO(kTag) << "(f3) none refused: " << noneRefusedStatus.value.key << " | "
							 << noneRefusedStatus.reason.key;
		check(noneRefusedStatus.state == eStageState::Running && noneRefusedStatus.value.key == "pipeline.valRateFmt" &&
				  noneRefusedStatus.reason.isEmpty() && noneRefusedStatus.reason.name.empty(),
			  "(f3) none refused: the IMU runs with no reason");

		Inputs disabled= noDevice;
		disabled.bImuEnabled= false;
		check(stateOf(disabled, id(S::Imu)) == eStageState::Inactive &&
				  reasonOf(disabled, id(S::Imu)) == "pipeline.whyImuDisabled",
			  "(f3) refused with the IMU off: the stage stays off");
	}

	// (g) Every text the rules return is in the string table, a format key
	// holds a format, and every status text in the table is reached
	{
		nlohmann::json table;
		{
			std::ifstream file("resources/localization/en.json");
			if (file.is_open())
				table= nlohmann::json::parse(file, nullptr, false);
		}
		const bool bHaveTable= table.is_object() && table.contains("pipeline") && table["pipeline"].is_object();
		check(bHaveTable, "(g) resources/localization/en.json has a pipeline section");
		if (bHaveTable)
		{
			const nlohmann::json& section= table["pipeline"];
			std::set<std::string> returned;
			auto noteText= [&](const StageText& text) {
				if (!text.isEmpty())
					returned.insert(text.key);
			};
			const std::vector<Fault> faults= makeFaults();
			for (const Shape& shape : k_shapes)
			{
				for (const Fault& fault : faults)
				{
					Inputs in= makeHealthy(shape.bFrontCameraMode, shape.cameraCount, shape.bImu, shape.bodyCamera);
					fault.apply(in);
					std::vector<PipelineStageId> stages=
						PipelineModel::getAllStages(shape.bFrontCameraMode, shape.cameraCount);
					// A stage of a camera the project lacks, as a stale selection asks for
					stages.push_back(id(S::Video, 7));
					for (const PipelineStageId& stage : stages)
					{
						const StageStatus status= PipelineModel::computeStatus(in, stage);
						noteText(status.value);
						noteText(status.reason);
						if (status.value.isEmpty())
						{
							MIKAN_LOG_ERROR(kTag) << "  no value for " << PipelineModel::toString(stage) << " under "
												  << fault.name << " on " << shape.name;
							failures++;
						}
					}
				}
			}

			int missing= 0;
			int badFormat= 0;
			for (const std::string& key : returned)
			{
				const std::string name= key.substr(std::string("pipeline.").size());
				if (!section.contains(name) || !section[name].is_string())
				{
					MIKAN_LOG_ERROR(kTag) << "  not in the table: " << key;
					missing++;
					continue;
				}
				const bool bIsFormat= name.size() > 3 && name.compare(name.size() - 3, 3, "Fmt") == 0;
				const bool bHasSpecifier= section[name].get<std::string>().find('%') != std::string::npos;
				if (bIsFormat != bHasSpecifier)
				{
					MIKAN_LOG_ERROR(kTag) << "  format mismatch: " << key;
					badFormat++;
				}
			}
			check(missing == 0, "(g) every returned text is in the table");
			check(badFormat == 0, "(g) a key ends in Fmt exactly when its text has a specifier");

			int unreached= 0;
			for (auto it= section.begin(); it != section.end(); ++it)
			{
				const std::string& name= it.key();
				const bool bStatusText= name.compare(0, 3, "val") == 0 || name.compare(0, 3, "why") == 0;
				if (bStatusText && returned.count("pipeline." + name) == 0)
				{
					MIKAN_LOG_ERROR(kTag) << "  never returned: pipeline." << name;
					unreached++;
				}
			}
			check(unreached == 0, "(g) every status text in the table is reached by some input");

			int missingNames= 0;
			for (int index= 0; index < (int)S::Count; ++index)
			{
				for (const char* key : {PipelineModel::getNameKey((S)index), PipelineModel::getDescriptionKey((S)index)})
				{
					const std::string name= std::string(key).substr(std::string("pipeline.").size());
					if (!section.contains(name))
					{
						MIKAN_LOG_ERROR(kTag) << "  not in the table: " << key;
						missingNames++;
					}
				}
			}
			for (const eStageState state : {eStageState::Running, eStageState::Degraded, eStageState::Inactive, eStageState::NotConfigured})
			{
				const std::string name= std::string(PipelineModel::getStateKey(state)).substr(std::string("pipeline.").size());
				missingNames+= section.contains(name) ? 0 : 1;
			}
			check(missingNames == 0, "(g) every stage has a name and a description, every state a label");
		}
	}

	MIKAN_LOG_INFO(kTag) << (failures == 0 ? "ALL PASSED" : "FAILED") << " (" << failures << " failures)";
	return failures == 0 ? 0 : 1;
}

MIKAN_REGISTER_TEST("--test-pipeline-model",
					"Pipeline model: layout per project shape, stage ids, status rules, string table coverage",
					eTestCategory::SelfTest, runPipelineModelTest)
