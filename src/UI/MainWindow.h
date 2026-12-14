#pragma once

#include <filesystem>
#include <memory>
#include <string>
#include <vector>

#include "AudioPanel.h" // MicrophoneReadout
#include "AvatarRetarget.h"
#include "NewProjectModal.h"
#include "PipelineModel.h"
#include "FrontCameraRetarget.h"
#include "RetargetStage.h"
#include "CustomPose.h"
#include "DeviceAccessInstaller.h"
#include "FaceProfileRunner.h"
#include "ForearmReachWatch.h"
#include "Scene3dPanel.h" // SceneGizmos
#include "SettingsPanels.h" // TrackingPanelState
#include "VisionThread.h"    // VisionPreviewFrame

class App;
class AutomationServer;
class AvatarFaceTab;
class AvatarMouthReadout;
class AvatarPanel;
class CalibrationPanel;
class DevicePanel;
class FaceExprEditorWindow;
class MainMenuScreen;
class PerformancePanel;
class PinnedStageWindows;
class PipelinePanel;
class Scene3dPanel;
class SetupFlow;
class StageContent;
class StageView;
class StageInspector;
class TimelinePanel;
class VideoPreviewPanel;
class VideoPrivacy;
class WizardHost;
enum class eWizardKind;

// Owns the ImGui layout: dockspace, menu bar, all panels and the wizard host.
// Created after ImGui/GL are initialized.
class MainWindow
{
public:
	explicit MainWindow(App* app);
	~MainWindow();

	// Per-frame UI update (inside an active ImGui frame)
	void update(float deltaSeconds);

	// Reopens each configured camera's device/mode (called when a project is
	// activated)
	void tryRestoreVideoDeviceFromConfig();

	// Re-syncs the device panel's cached device list and per-camera state
	// with the config and the open devices
	void refreshDevicePanelState();

	// Registers the command namespaces the window's panels own (the
	// expression editor's face namespace), once the server exists
	void registerAutomation(AutomationServer* server);

	// The window's copies of the vision thread's latest output (the thread's
	// fetch is one-shot, so other readers on the main thread read these)
	const TrackingFrameResult& getLatestFused() const { return m_latestFused; }
	// The front-camera pipeline's pose and solve state for that result, an invalid
	// pose and an empty state when the position pipeline posed it
	const AvatarPose& getLatestFrontCameraPose() const
	{
		return m_latestRetarget.bFrontCameraState ? m_latestRetarget.pose : m_noFrontCameraPose;
	}
	const FrontCameraRetarget::SolveState& getLatestFrontCameraState() const
	{
		return m_latestRetarget.frontCameraState;
	}

	// The installer that grants this user access to a refused controller, for
	// the guided setup's controller step. The main window reaps it every frame.
	DeviceAccessInstaller* getDeviceAccessInstaller() { return &m_deviceAccessInstaller; }

private:
	// The MainMenu app state: draws the startup menu and dispatches its
	// actions to App
	void drawMainMenu();
	void drawDockspaceAndMenuBar();
	// Manual wizard launches (menu, panels). Refused while a wizard or the
	// guided setup flow is running. A camera calibration wizard shows video,
	// so its launch goes through the video warning first.
	void launchWizard(eWizardKind kind, int cameraIndex= 0);
	// Decides which cameras' video is shown this frame and tells the camera
	// view, before any frame is handed to it
	void updateVideoVisibility();
	// Global hotkeys, active anywhere in the tracking UI: fires the action
	// bound to any key pressed this frame (the table is in the source file)
	void handleHotkeys();
	// The diagnostic dump: at once, or after a settle countdown so the user
	// can get into the pose it captures. Both land in performDiagnosticDump
	// after the avatar is posed for the frame, so the avatar's render and
	// the vision thread's state describe the same pose.
	void dumpDiagnostics();
	void dumpDiagnosticsDelayed();
	void performDiagnosticDump(const std::vector<SceneCameraView>& cameras,
							   const std::vector<const TrackingFrameResult*>& perCameraResults);
	void toggleRecording();
	// Restores one camera's persisted device by path, then by friendly name
	bool restoreCameraDevice(int cameraIndex);

	App* m_app;

	std::unique_ptr<MainMenuScreen> m_mainMenuScreen;
	// The File menu's New Project prompt, drawn in the dock host window
	NewProjectModal m_newProjectModal;
	std::unique_ptr<VideoPreviewPanel> m_videoPreviewPanel;
	// Which cameras' video the camera view may show, and the prompts in
	// front of showing it. Nothing of it is stored.
	std::unique_ptr<VideoPrivacy> m_videoPrivacy;
	std::unique_ptr<Scene3dPanel> m_scene3dPanel;
	std::unique_ptr<DevicePanel> m_devicePanel;
	std::unique_ptr<CalibrationPanel> m_calibrationPanel;
	std::unique_ptr<WizardHost> m_wizardHost;
	std::unique_ptr<TimelinePanel> m_timelinePanel;
	// The Retarget stage's sections, which the Inspector hosts, and the
	// preview pose and elbow gizmo toggles the scene reads
	std::unique_ptr<AvatarPanel> m_avatarPanel;
	// The expression editor the Profile stage's Edit buttons open, updated
	// after the Inspector on the same shown frame
	std::unique_ptr<FaceExprEditorWindow> m_faceExprEditor;
	// The Profile stage's face profile editor and mouth readout, and the
	// Microphone stage's sections, which the Inspector hosts
	std::unique_ptr<AvatarFaceTab> m_faceTab;
	std::unique_ptr<AudioPanel> m_audioPanel;
	std::unique_ptr<AvatarMouthReadout> m_mouthReadout;
	std::unique_ptr<PipelinePanel> m_pipelinePanel;
	std::unique_ptr<StageInspector> m_stageInspector;
	// The central view over the preview and scene panels, following the
	// strip's selection
	std::unique_ptr<StageView> m_stageView;
	// The stages pinned into windows of their own, each its view and its
	// inspector on the shown frame
	std::unique_ptr<PinnedStageWindows> m_pinnedWindows;
	// The frame loop's timings and their recent history, live or the shown
	// take's
	std::unique_ptr<PerformancePanel> m_performancePanel;
	// The stage sections the Inspector hosts, drawn from the device,
	// calibration, audio and avatar panels, the tracking and OSC sections and
	// the face profile editor
	std::unique_ptr<StageContent> m_stageContent;
	// Guided new-project setup chain; needs the wizards above, so it is
	// constructed last (in the constructor body)
	std::unique_ptr<SetupFlow> m_setupFlow;

	// Latest per-camera previews + the fused result (kept between updates so
	// the UI still has data when no new frame arrived this tick)
	std::vector<VisionPreviewFrame> m_latestPreviews;
	TrackingFrameResult m_latestFused;
	// The fusion diagnostics behind m_latestFused
	FusionDiagnostics m_latestFusionDiagnostics;
	// What the vision thread's retarget stage made of that result: the pose
	// the stream carries, the source pose after the loss stage, and in front-camera
	// mode the solve behind the pose
	RetargetResult m_latestRetarget;
	AvatarPose m_noFrontCameraPose;
	// An immediate dump requested this frame, taken after the avatar update
	bool m_bDumpPending= false;

	// The frame every view and readout shows this UI frame: the Timeline's
	// replayed frame while its replay view is on, the live output otherwise.
	// Computed once per update, after the Timeline has advanced. The wizards,
	// the camera overlays, the dump and the hold-still test read the live
	// members above, never this.
	struct ShownFrame
	{
		bool bReplay= false;
		const TrackingFrameResult* fused= nullptr;
		// One entry per camera, null where a camera has no result
		std::vector<const TrackingFrameResult*> perCamera;
		// The config the frame was produced under: the recording's snapshot
		// in replay, the project's live
		const AppConfig* config= nullptr;
		// The body model each camera of that config runs, none where it runs
		// none: the take's, decided once per load, in replay, and the live
		// config's otherwise
		std::vector<std::optional<eBodyPoseBackend>> bodyBackends;
	};
	ShownFrame m_shown;
	// What fusion reported for the shown frame, refilled with it. The
	// Fusion stage's sections read it in place.
	FusionReadout m_fusionReadout;
	// The forearm reach warning over the shown frames, behind the readout's
	// forearmNeededMeters
	ForearmReachWatch m_forearmReachWatch;
	// What the wrist IMUs reported for the shown frame, refilled with it. The
	// IMU stage's sections read it in place.
	ImuReadout m_imuReadout;
	// Grants this user access to a refused controller, started from the IMU
	// stage's inputs and reaped once a frame
	DeviceAccessInstaller m_deviceAccessInstaller;
	// What the phone stream and the microphone reported for the shown frame,
	// refilled with it. The Phone and Microphone stages' sections read them
	// in place.
	FaceReadout m_faceReadout;
	MicrophoneReadout m_microphoneReadout;
	// What the OSC stream reported for the shown frame, refilled with it. The
	// Output stage's sections read it in place.
	OscReadout m_oscReadout;
	void updateShownFrame(const std::vector<const TrackingFrameResult*>& livePerCamera);
	void updateFusionReadout();
	void updateImuReadout();
	void updateFaceReadouts();
	void updateOscReadout();
	// The front-camera solve behind the shown avatar pose (its state null when the
	// shown frame is not a front-camera frame), refilled when the avatar is
	// posed for the shown frame. The pipeline's status rules and the Front-camera
	// solver stages' sections read it, the sections in place.
	FrontCameraReadout m_frontCameraReadout;
	void updateFrontCameraReadout(const FrontCameraRetarget::SolveState* state);
	// The source pose behind the shown avatar pose (null when the shown frame
	// has none), refilled when the avatar is posed for the shown frame. The
	// Source pose and Delivery rules stages' sections read it in place.
	SourcePoseReadout m_sourcePoseReadout;
	void updateSourcePoseReadout(const RetargetResult* result);
	// The scene's source pose layer on the same result, its head drawn at the
	// head the frame measured (the position pipeline's head is a world
	// frame) or at the posed avatar's head (the front-camera pipeline's is a
	// rotation alone); null for either draws no head
	void updateSceneSourcePose(const RetargetResult* result, const TrackingFrameResult::HeadPose* measuredHead,
							   const glm::vec3* posedHeadWorld);

	// What the pipeline's status rules read, gathered once per update after
	// the avatar is posed for the shown frame
	PipelineStatusInputs m_pipelineInputs;
	void gatherPipelineInputs();
	bool handlePipelineAutomation(const std::vector<std::string>& args, std::vector<std::string>& outLines,
								  std::string& outError);
	// scene camera: the Stage View's orbit camera, its angles, radius and
	// target in world space; with a verb, sets them, frames the head or
	// turns to a named side
	bool handleSceneAutomation(const std::vector<std::string>& args, std::vector<std::string>& outLines,
							   std::string& outError);
	// video: which cameras' video is shown and why, the open video prompt
	// and the running streaming program; with a verb, opens the prompt for a
	// camera, shows or hides a camera's video, or closes the prompt
	bool handleVideoAutomation(const std::vector<std::string>& args, std::vector<std::string>& outLines,
							   std::string& outError);
	// performance source: the Performance panel's source, the samples its
	// chart holds and the marked sample's total; with a source, sets it
	bool handlePerformanceAutomation(const std::vector<std::string>& args, std::vector<std::string>& outLines,
									 std::string& outError);
	// pipeline fx: a chain's value-or-function setting, its compile state,
	// and what the shown frame evaluated it to; with a form, sets it
	bool handleFxAutomation(const std::vector<std::string>& args, std::vector<std::string>& outLines,
							std::string& outError);
	// pipeline goal: an arm chain's goal offset and the shown frame's wrist
	// goal in world space; with three numbers, sets the offset
	bool handleGoalAutomation(const std::vector<std::string>& args, std::vector<std::string>& outLines,
							  std::string& outError);
	// pipeline mapping: an arm chain's stored mapping and the IK weight the
	// shown frame solved the arm at; with a mapping, sets it
	bool handleMappingAutomation(const std::vector<std::string>& args, std::vector<std::string>& outLines,
								 std::string& outError);
	// pipeline limit: a joint limit of the rig in degrees; with a value,
	// sets it through the rig's edit path
	bool handleLimitAutomation(const std::vector<std::string>& args, std::vector<std::string>& outLines,
							   std::string& outError);
	// pipeline loss: a chain's stored loss policy, what the project's
	// pipeline resolves it to, and the chain's state on the shown frame; with
	// a field and a value, sets that field through the chains' edit path
	bool handleLossAutomation(const std::vector<std::string>& args, std::vector<std::string>& outLines,
							  std::string& outError);

	TrackingPanelState m_trackingPanelState;

	// The pose the scene shows. Live it is the vision thread's, the one the
	// stream carries. Over a replay and for the Rest and Demo preview poses
	// the window's own retarget stage solves it, a replay through the
	// playhead, which plays forward steps and pre-rolls a scrub.
	RetargetStage m_displayStage;
	// The face profile over the custom pose's face inputs
	FaceProfileRunner m_customFaceRunner;
	FaceSources m_customFace;
	RetargetResult m_displayResult;
	RetargetPlayhead m_replayPlayhead;
	AvatarPose m_avatarPose;
	// Which feed the scene last showed (live, replay, or a preview pose), so
	// a switch starts the window's stage over
	int m_avatarPoseFeed= -1;
	// Poses the scene's avatar and fills the elbow hint gizmos from it
	void updateDisplayAvatar(SceneGizmos& outGizmos);
	// The cameras the scene can look through, from the shown frame's config:
	// the capture's, the front-camera solve's placement of its camera when one is
	// shown (frontCameraState), and the view's chosen camera, the front-camera one
	// placed the same way in a front-camera project, any other by its calibration;
	// and the solve's chains drawn beside the avatar
	void updateSceneCameraMatch(const FrontCameraRetarget::SolveState* frontCameraState,
								const AvatarSkeleton* skeleton);
	// The project the view's camera choice was made in
	std::filesystem::path m_povProjectDirectory;
	// The window's stage brought to the Timeline's current frame: a
	// front-camera recording's frames through the front-camera pipeline under the
	// recorded config (a frame it cannot solve through the position
	// pipeline), any other through the position pipeline with the
	// recording's lengths and loss rules. A frame already solved runs the
	// target solve alone, so a rig edit shows. Returns the front-camera solve state
	// when the front-camera pipeline posed it.
	const FrontCameraRetarget::SolveState* updateReplayRetarget(const class AppConfig& liveConfig,
														   const AvatarRigSettings& rig,
														   const std::shared_ptr<const AvatarSkeleton>& skeleton);
	// Writes a dragged elbow hint back into the rig settings
	void applyGizmoDrags(const SceneGizmos& gizmos);
	// The chain mode the scene's avatar is posed from: the panel's while the
	// chains' settings are shown, in the Inspector or a pinned window, and
	// tracking otherwise
	eChainMode getShownChainMode() const;
	// The rig and the chains as a gizmo drag found them, which Escape puts back
	std::vector<SceneGizmoHandle> m_gizmoHandles;
	// The custom pose the display stage last solved, the epoch its source
	// clock carries, bumped when the pose or the feed changes, and that
	// clock's time, which runs on the UI's frames
	std::string m_customPoseShownId;
	uint32_t m_customPoseEpoch= 0;
	double m_customPoseClockMs= 0.0;
	bool m_bGizmoDragStartValid= false;
	AvatarRigSettings m_gizmoDragStartRig;
	RetargetChains m_gizmoDragStartChains;
	CustomPose m_gizmoDragStartPose;
	// scene gizmo: the setting the scene's gizmo is attached to, its stored
	// value and the selected chain's handles; with a verb, attaches it or
	// sets the value
	bool handleSceneGizmoAutomation(const std::vector<std::string>& args, std::vector<std::string>& outLines,
									std::string& outError);

	// Panel visibility, the View menu's toggles and the close box of a panel's
	// window. Not persisted: every panel is shown again on the next launch.
	bool m_bShowStageViewPanel= true;
	// The diagnostic panels start hidden, and the View menu shows them
	bool m_bShowTimelinePanel= false;
	bool m_bShowLogPanel= false;
	bool m_bShowSettingsPanel= false;
	bool m_bShowPipelinePanel= true;
	bool m_bShowInspectorPanel= true;
	bool m_bShowPerformancePanel= false;
	bool m_bDockLayoutInitialized= false;
	// View > Reset Layout: rebuild the default dock layout on the next frame
	bool m_bResetDockLayout= false;
	// Frames until the freshly built layout's front tabs are chosen, once
	// every docked window has been submitted
	int m_dockFrontTabsCountdown= 0;
};
