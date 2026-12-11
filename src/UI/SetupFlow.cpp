#include "SetupFlow.h"

#include <cmath>

#include "imgui.h"

#include "App.h"
#include "AppConfig.h"
#include "AvatarTypes.h"
#include "CameraMath.h"
#include "BodyCalibrationWizard.h"
#include "ExtrinsicsWizard.h"
#include "HandCalibrationWizard.h"
#include "IntrinsicsWizard.h"
#include "LensPatternPrompt.h"
#include "MainWindow.h"
#include "MountingWizard.h"
#include "LocText.h"
#include "InstallPaths.h"
#include "PathUtils.h"
#include "PatternExport.h"
#include "VideoCaptureSystem.h"
#include "VideoPreviewPanel.h"
#include "VideoPrivacy.h"
#include "VisionThread.h"
#include "WebcamIntrinsicsTable.h"

#include "tinyfiledialogs.h"

static constexpr float k_promptWrapWidth= 440.f;
static const ImVec4 k_colorGood(0.4f, 1.f, 0.5f, 1.f);
static const ImVec4 k_colorWait(1.f, 0.85f, 0.3f, 1.f);
// How long after the handedness step switches the flip setting a swap still
// reported is the camera's, not the solver catching up with the switch
static constexpr float k_handednessSettleSeconds= 3.f;

// Opens (if needed) and begins a viewport-centered modal for the current step
static bool beginCenteredModal(const char* title)
{
	const ImGuiViewport* viewport= ImGui::GetMainViewport();
	const ImVec2 center(viewport->WorkPos.x + viewport->WorkSize.x * 0.5f,
						viewport->WorkPos.y + viewport->WorkSize.y * 0.5f);
	ImGui::SetNextWindowPos(center, ImGuiCond_Appearing, ImVec2(0.5f, 0.5f));

	if (!ImGui::IsPopupOpen(title))
		ImGui::OpenPopup(title);
	return ImGui::BeginPopupModal(title, nullptr, ImGuiWindowFlags_AlwaysAutoResize);
}

SetupFlow::SetupFlow(App* app, MainWindow* mainWindow, VideoPreviewPanel* previewPanel,
					 const WizardSet& wizards)
	: m_app(app)
	, m_mainWindow(mainWindow)
	, m_previewPanel(previewPanel)
	, m_wizards(wizards)
	, m_patternPrompt(std::make_unique<LensPatternPrompt>())
	, m_intrinsicsPattern(eIntrinsicsPattern::PrintedCharuco)
	, m_lensTableMatch(std::make_unique<WebcamTableMatch>())
{
}

SetupFlow::~SetupFlow()= default;

void SetupFlow::begin()
{
	m_trackingSetup= eTrackingSetup::DualOverhead;
	transitionTo(eStep::TrackingSetup);
}

void SetupFlow::update()
{
	switch (m_step)
	{
		case eStep::Inactive:
			break;
		case eStep::TrackingSetup:
			updateTrackingSetupPrompt();
			break;
		case eStep::AvatarLoad:
			updateAvatarLoadPrompt();
			break;
		case eStep::VideoWarning:
			updateVideoWarningPrompt();
			break;
		case eStep::CameraSelection:
			updateCameraSelectionPrompt();
			break;
		case eStep::CharucoPrint:
			updateCharucoPrintPrompt();
			break;
		case eStep::ArucoPrint:
			updateArucoPrintPrompt();
			break;
		case eStep::HandednessCheck:
			updateHandednessCheckPrompt();
			break;
		case eStep::NeutralCapture:
			updateNeutralCapturePrompt();
			break;
		case eStep::ConfirmCancel:
			updateConfirmCancelPrompt();
			break;
		default:
			updateRunningWizardStep();
			break;
	}
}

int SetupFlow::getRequiredCameraCount(eTrackingSetup setup)
{
	switch (setup)
	{
		case eTrackingSetup::SingleFront:
		case eTrackingSetup::SingleDesk:
			return 1;
		case eTrackingSetup::TriCameraFront:
			return 3;
		default:
			return 2;
	}
}

SetupFlow::eStep SetupFlow::stepCompletedByLensChoice(eLensChoice choice)
{
	return choice == eLensChoice::Table || choice == eLensChoice::Skip ? eStep::IntrinsicsRunning
																		 : eStep::CharucoPrint;
}

SetupFlow::eStep SetupFlow::nextStep(eTrackingSetup setup, eStep completed)
{
	const bool bSingleCamera= setup == eTrackingSetup::SingleFront || setup == eTrackingSetup::SingleDesk;
	switch (completed)
	{
		case eStep::TrackingSetup:
			return bSingleCamera ? eStep::AvatarLoad : eStep::VideoWarning;
		case eStep::AvatarLoad:
			return eStep::VideoWarning;
		case eStep::VideoWarning:
			return eStep::CameraSelection;
		case eStep::CameraSelection:
			return eStep::CharucoPrint;
		case eStep::CharucoPrint:
			return eStep::IntrinsicsRunning;
		case eStep::IntrinsicsRunning:
			// The front-camera retarget has no world to calibrate: the camera is
			// the world, and the neutral capture is its only reference
			return setup == eTrackingSetup::SingleFront ? eStep::HandednessCheck : eStep::ArucoPrint;
		case eStep::HandednessCheck:
			return setup == eTrackingSetup::SingleFront ? eStep::NeutralCapture : eStep::Inactive;
		case eStep::ArucoPrint:
			return eStep::ExtrinsicsRunning;
		case eStep::ExtrinsicsRunning:
			return eStep::HandCalibRunning;
		case eStep::HandCalibRunning:
			// The JoyCon variant calibrates the IMU mounting next; the
			// tri-camera and single-desk variants measure the body on their
			// body-pose camera; the plain dual variant has neither (body pose
			// stays off by design)
			if (setup == eTrackingSetup::DualOverheadJoyCons)
				return eStep::MountingRunning;
			if (setup == eTrackingSetup::TriCameraFront || setup == eTrackingSetup::SingleDesk)
				return eStep::BodyCalibRunning;
			return eStep::Inactive;
		default:
			return eStep::Inactive;
	}
}

void SetupFlow::advanceFrom(eStep completed)
{
	const eStep next= nextStep(m_trackingSetup, completed);
	if (next == eStep::Inactive)
		finish();
	else
		transitionTo(next);
}

void SetupFlow::transitionTo(eStep step)
{
	m_step= step;
	m_bWizardLaunched= false;

	AppConfig* config= m_app->getConfig();
	switch (step)
	{
		case eStep::CameraSelection:
		{
			// Size the config and capture slots up front, so each device can
			// stream a live preview the moment it is picked (a name alone
			// rarely says which physical camera is which)
			const int requiredCameras= getRequiredCameraCount(m_trackingSetup);
			while ((int)config->cameras.size() < requiredCameras)
				config->cameras.emplace_back();
			for (int slotIndex= 0; slotIndex < requiredCameras; ++slotIndex)
			{
				// 720p default, matching DevicePanel's Add Camera: two
				// uncompressed 1080p streams can exceed one USB controller
				if (config->camera(slotIndex).video.modeName.empty())
					config->camera(slotIndex).video.modeName= "1280x720@30fps (NV12)";
			}
			m_app->applyCameraCountChange();
			m_mainWindow->refreshDevicePanelState();
			m_app->getVideoCapture()->refreshDeviceList();
			m_selectedDeviceIndices.assign(requiredCameras, -1);
			break;
		}
		case eStep::CharucoPrint:
			// A new project has no choice stored: one camera shows the
			// pattern on a phone, and a rig keeps the printed board
			m_intrinsicsPattern= getRequiredCameraCount(m_trackingSetup) == 1
									 ? eIntrinsicsPattern::PhoneChessboard
									 : eIntrinsicsPattern::PrintedCharuco;
			m_lensChoice= eLensChoice::Phone;
			m_bLensTableChecked= false;
			m_bLensTableMatch= false;
			m_nominalDiagonalFovDegrees= (float)k_defaultNominalDiagonalFovDegrees;
			m_boardCols= config->charucoBoard.cols;
			m_boardRows= config->charucoBoard.rows;
			m_boardSquareLengthMM= (float)config->charucoBoard.squareLengthMM;
			m_boardMarkerLengthMM= (float)config->charucoBoard.markerLengthMM;
			break;
		case eStep::IntrinsicsRunning:
			m_intrinsicsCameraIndex= 0;
			break;
		case eStep::ArucoPrint:
			m_arucoMarkerLengthMM= (float)config->camera(0).extrinsics.markerLengthMM;
			break;
		case eStep::HandednessCheck:
			// The front-camera stage picks up the intrinsics just calibrated, so
			// its solve says where the hand slots sit against the body
			m_bHandednessFlipApplied= false;
			m_bHandednessMatched= false;
			m_handednessFlipAgeSeconds= 0.f;
			m_app->getVisionThread()->requestConfigRefresh();
			break;
		case eStep::NeutralCapture:
			// The front-camera stage picks up the intrinsics just calibrated, so
			// the avatar follows the user through the capture
			m_neutralCapture.reset();
			m_app->getVisionThread()->requestConfigRefresh();
			break;
		default:
			break;
	}
}

void SetupFlow::enterConfirmCancel()
{
	m_stepBeforeConfirm= m_step;
	m_step= eStep::ConfirmCancel;
}

void SetupFlow::finish()
{
	m_app->getConfig()->save();
	m_step= eStep::Inactive;
}

void SetupFlow::requestDiscardProject()
{
	m_step= eStep::Inactive;
	m_app->requestDiscardNewProject();
}

void SetupFlow::updateTrackingSetupPrompt()
{
	if (!beginCenteredModal(locWindowTitle("windows.modalTrackingSetup")))
		return;

	ImGui::PushTextWrapPos(k_promptWrapWidth);
	ImGui::TextUnformatted(locText("setupFlow.trackingSetupPrompt"));
	ImGui::Spacing();

	int setup= (int)m_trackingSetup;
	ImGui::RadioButton(locLabel("setupFlow.dualOverheadRadio"), &setup, (int)eTrackingSetup::DualOverhead);
	ImGui::TextDisabled("%s", locText("setupFlow.dualOverheadHint"));
	ImGui::RadioButton(locLabel("setupFlow.dualOverheadJoyConsRadio"), &setup,
					   (int)eTrackingSetup::DualOverheadJoyCons);
	ImGui::TextDisabled("%s", locText("setupFlow.dualOverheadJoyConsHint"));
	ImGui::RadioButton(locLabel("setupFlow.triCameraFrontRadio"), &setup,
					   (int)eTrackingSetup::TriCameraFront);
	ImGui::TextDisabled("%s", locText("setupFlow.triCameraFrontHint"));
	ImGui::RadioButton(locLabel("setupFlow.singleFrontRadio"), &setup,
					   (int)eTrackingSetup::SingleFront);
	ImGui::TextDisabled("%s", locText("setupFlow.singleFrontHint"));
	ImGui::RadioButton(locLabel("setupFlow.singleDeskRadio"), &setup,
					   (int)eTrackingSetup::SingleDesk);
	ImGui::TextDisabled("%s", locText("setupFlow.singleDeskHint"));
	m_trackingSetup= (eTrackingSetup)setup;
	ImGui::PopTextWrapPos();

	ImGui::Separator();
	if (ImGui::Button(locLabel("common.next"), ImVec2(120, 0)))
	{
		ImGui::CloseCurrentPopup();
		advanceFrom(eStep::TrackingSetup);
	}
	ImGui::SameLine();
	if (ImGui::Button(locLabel("common.cancel"), ImVec2(120, 0)))
	{
		ImGui::CloseCurrentPopup();
		enterConfirmCancel();
	}
	ImGui::EndPopup();
}

void SetupFlow::updateAvatarLoadPrompt()
{
	if (!beginCenteredModal(locWindowTitle("windows.modalLoadAvatar")))
		return;

	AppConfig* config= m_app->getConfig();

	ImGui::PushTextWrapPos(k_promptWrapWidth);
	ImGui::TextUnformatted(locText("setupFlow.avatarLoadPrompt"));
	ImGui::PopTextWrapPos();
	ImGui::Spacing();

	if (ImGui::Button(locLabel("setupFlow.chooseAvatarButton"), ImVec2(-1, 0)))
	{
		// Seed the dialog at the shipped samples the first time, at the
		// current model afterwards
		std::string defaultPath= (InstallPaths::getDataDirectory() / "models" / "avatars" / "").string();
		if (!config->avatar.modelPath.empty())
			defaultPath= m_app->resolveAvatarPath(config->avatar.modelPath).string();

		const char* filterPatterns[]= {"*.vrm"};
		const char* selectedPath= tinyfd_openFileDialog(
			locText("avatarPanel.browseDialogTitle"), defaultPath.c_str(), 1, filterPatterns,
			locText("avatarPanel.browseDialogFilterDescription"), 0);
		if (selectedPath != nullptr)
		{
			const std::filesystem::path path= PathUtils::utf8ToPath(selectedPath);
			if (m_app->loadAvatar(path))
			{
				config->avatar.modelPath= PathUtils::pathToUtf8(path);
				config->markDirty();
			}
		}
	}

	const std::shared_ptr<const AvatarModel> avatarModel= m_app->getAvatarModel();
	const std::string& loadError= m_app->getAvatarLoadError();
	if (avatarModel != nullptr)
	{
		std::string shownName= avatarModel->meta.name;
		if (shownName.empty())
			shownName= PathUtils::pathToUtf8(
				PathUtils::utf8ToPath(config->avatar.modelPath).filename());
		ImGui::TextColored(k_colorGood, locText("setupFlow.avatarLoadedFmt"), shownName.c_str());
	}
	else if (!loadError.empty())
	{
		ImGui::PushTextWrapPos(k_promptWrapWidth);
		ImGui::TextColored(k_colorWait, locText("setupFlow.avatarLoadErrorFmt"), loadError.c_str());
		ImGui::PopTextWrapPos();
	}
	else
	{
		ImGui::TextColored(k_colorWait, "%s", locText("setupFlow.noAvatarLoaded"));
	}

	ImGui::Separator();
	ImGui::BeginDisabled(avatarModel == nullptr);
	if (ImGui::Button(locLabel("common.next"), ImVec2(120, 0)))
	{
		ImGui::CloseCurrentPopup();
		advanceFrom(eStep::AvatarLoad);
	}
	ImGui::EndDisabled();
	ImGui::SameLine();
	if (ImGui::Button(locLabel("common.cancel"), ImVec2(120, 0)))
	{
		ImGui::CloseCurrentPopup();
		enterConfirmCancel();
	}
	ImGui::EndPopup();
}

void SetupFlow::updateVideoWarningPrompt()
{
	if (!beginCenteredModal(locWindowTitle("windows.modalSetupVideoWarning")))
		return;

	ImGui::PushTextWrapPos(k_promptWrapWidth);
	ImGui::TextUnformatted(locText("setupFlow.videoWarningPrompt"));
	VideoPrivacy::drawStreamingWarning(m_streamingWatch.poll());
	ImGui::PopTextWrapPos();

	ImGui::Separator();
	if (ImGui::Button(locLabel("common.continueLabel"), ImVec2(120, 0)))
	{
		ImGui::CloseCurrentPopup();
		advanceFrom(eStep::VideoWarning);
	}
	ImGui::SameLine();
	if (ImGui::Button(locLabel("common.cancel"), ImVec2(120, 0)))
	{
		ImGui::CloseCurrentPopup();
		enterConfirmCancel();
	}
	ImGui::EndPopup();
}

void SetupFlow::updateCameraSelectionPrompt()
{
	if (!beginCenteredModal(locWindowTitle("windows.modalSelectCameras")))
		return;

	VideoCaptureSystem* videoCapture= m_app->getVideoCapture();
	const int requiredCameras= getRequiredCameraCount(m_trackingSetup);

	ImGui::PushTextWrapPos(k_promptWrapWidth);
	ImGui::TextUnformatted(locText("setupFlow.pickCameraPrompt"));
	ImGui::PopTextWrapPos();
	ImGui::Spacing();

	for (int slotIndex= 0; slotIndex < requiredCameras; ++slotIndex)
	{
		const bool bFrontCamera=
			(m_trackingSetup == eTrackingSetup::TriCameraFront && slotIndex == 2) ||
			(m_trackingSetup == eTrackingSetup::SingleFront && slotIndex == 0);
		const std::string label= bFrontCamera
			? locFormat("setupFlow.frontCameraLabel")
			: locFormat("setupFlow.overheadCameraLabelFmt", slotIndex + 1);

		int& selected= m_selectedDeviceIndices[slotIndex];
		std::string previewName= locText("setupFlow.selectCameraPlaceholder");
		if (selected >= 0)
		{
			std::string name;
			if (videoCapture->getDeviceFriendlyName((size_t)selected, name))
				previewName= name;
			else
				selected= -1; // the device list changed underneath the pick
		}

		if (ImGui::BeginCombo(label.c_str(), previewName.c_str()))
		{
			for (int deviceIndex= 0; deviceIndex < (int)videoCapture->getDeviceCount(); ++deviceIndex)
			{
				std::string name;
				if (!videoCapture->getDeviceFriendlyName((size_t)deviceIndex, name))
					continue;

				bool bTakenElsewhere= false;
				for (int otherSlot= 0; otherSlot < requiredCameras; ++otherSlot)
					bTakenElsewhere|= otherSlot != slotIndex &&
									  m_selectedDeviceIndices[otherSlot] == deviceIndex;

				ImGui::PushID(deviceIndex);
				ImGui::BeginDisabled(bTakenElsewhere);
				if (ImGui::Selectable(name.c_str(), selected == deviceIndex) &&
					selected != deviceIndex)
				{
					selected= deviceIndex;
					openSelectedDevice(slotIndex);
				}
				ImGui::EndDisabled();
				ImGui::PopID();
			}
			ImGui::EndCombo();
		}

		// Live preview of the picked device, so the name can be matched to
		// the physical camera
		const uint32_t previewTextureId= m_previewPanel->getCameraTextureId(slotIndex);
		if (selected >= 0 && previewTextureId != 0)
		{
			const float previewWidth= 220.f;
			const float previewHeight= previewWidth / m_previewPanel->getCameraAspect(slotIndex);
			ImGui::Image((ImTextureID)(intptr_t)previewTextureId,
						 ImVec2(previewWidth, previewHeight));
		}
		ImGui::Spacing();
	}

	if (ImGui::Button(locLabel("setupFlow.refreshDevicesButton")))
		videoCapture->refreshDeviceList();

	bool bReady= true;
	for (int slotIndex= 0; slotIndex < requiredCameras; ++slotIndex)
	{
		bReady&= m_selectedDeviceIndices[slotIndex] >= 0 &&
				 videoCapture->getIsDeviceOpen(slotIndex);
	}

	if (m_trackingSetup == eTrackingSetup::DualOverheadJoyCons)
	{
		ImGui::SeparatorText(locText("setupFlow.wristJoyConsHeader"));
		VisionThread* visionThread= m_app->getVisionThread();
		for (int sideIndex= 0; sideIndex < 2; ++sideIndex)
		{
			const ImuSideStatus status= visionThread->getImuSideStatus((eHandSide)sideIndex);
			const char* connectedKey= sideIndex == 0 ? "setupFlow.leftConnectedFmt" : "setupFlow.rightConnectedFmt";
			const char* notConnectedKey= sideIndex == 0 ? "setupFlow.leftNotConnected" : "setupFlow.rightNotConnected";
			if (status.deviceConnected)
				ImGui::TextColored(k_colorGood, locText(connectedKey), status.deviceName.c_str());
			else
			{
				ImGui::TextColored(k_colorWait, "%s", locText(notConnectedKey));
				bReady= false;
			}
		}
		ImGui::PushTextWrapPos(k_promptWrapWidth);
		// A controller the system refuses this user reads as not connected
		// above, and this dialog is modal, so the way to grant access is here
		SettingsPanels::drawImuDeviceAccessNotice(m_mainWindow->getDeviceAccessInstaller(),
												  visionThread->getImuRefusedDevices());
		ImGui::TextDisabled("%s", locText("setupFlow.pairingHint"));
		ImGui::PopTextWrapPos();
	}

	ImGui::Separator();
	ImGui::BeginDisabled(!bReady);
	if (ImGui::Button(locLabel("common.ok"), ImVec2(120, 0)))
	{
		ImGui::CloseCurrentPopup();
		applyCameraSelection();
		advanceFrom(eStep::CameraSelection);
	}
	ImGui::EndDisabled();
	ImGui::SameLine();
	if (ImGui::Button(locLabel("common.cancel"), ImVec2(120, 0)))
	{
		ImGui::CloseCurrentPopup();
		enterConfirmCancel();
	}
	ImGui::EndPopup();
}

void SetupFlow::openSelectedDevice(int slotIndex)
{
	VideoCaptureSystem* videoCapture= m_app->getVideoCapture();
	const int deviceIndex= m_selectedDeviceIndices[slotIndex];

	videoCapture->closeDevice(slotIndex);
	if (deviceIndex < 0)
		return;

	std::string devicePath;
	if (!videoCapture->getDevicePath((size_t)deviceIndex, devicePath))
		return;

	if (videoCapture->openDeviceByPath(slotIndex, devicePath))
	{
		videoCapture->setVideoModeByName(slotIndex,
										 m_app->getConfig()->camera(slotIndex).video.modeName);
		videoCapture->startStream(slotIndex);
	}
}

void SetupFlow::applyCameraSelection()
{
	AppConfig* config= m_app->getConfig();
	VideoCaptureSystem* videoCapture= m_app->getVideoCapture();
	const int requiredCameras= getRequiredCameraCount(m_trackingSetup);

	// The devices were already opened and streamed as they were picked (for
	// the live previews); this persists what is open as the project's cameras
	for (int slotIndex= 0; slotIndex < requiredCameras; ++slotIndex)
	{
		CameraProfile& profile= config->camera(slotIndex);
		profile.video.devicePath= videoCapture->getCurrentDevicePath(slotIndex);
		profile.video.deviceName= videoCapture->getCurrentDeviceFriendlyName(slotIndex);
	}

	// The camera that sees the user upright runs the body-pose stage: the
	// tri-camera front, or the one camera of the single desk variant. The
	// front-camera variant drives the avatar from its one camera, and the project's
	// mode runs the whole-body model there, whose shoulders, ears, face and
	// hand blocks the front-camera solve reads. Dual variants leave body pose off
	// everywhere.
	switch (m_trackingSetup)
	{
		case eTrackingSetup::TriCameraFront:
			config->camera(2).bodyPose.enabled= true;
			break;
		case eTrackingSetup::SingleDesk:
			config->camera(0).bodyPose.enabled= true;
			break;
		case eTrackingSetup::SingleFront:
			config->frontCamera.enabled= true;
			config->frontCamera.cameraIndex= 0;
			break;
		default:
			break;
	}
	config->imu.enabled= m_trackingSetup == eTrackingSetup::DualOverheadJoyCons;

	config->markDirty();
	m_mainWindow->refreshDevicePanelState();
}

void SetupFlow::updateLensPrompt()
{
	if (!beginCenteredModal(locWindowTitle("windows.modalPrintIntrinsicsBoard")))
		return;

	AppConfig* config= m_app->getConfig();

	// The table is keyed by frame size, which is known once a frame is in
	if (!m_bLensTableChecked && m_previewPanel->getCameraFrameSize(0, m_lensFrameWidth, m_lensFrameHeight))
	{
		m_bLensTableChecked= true;
		WebcamIntrinsicsTable table;
		m_bLensTableMatch= table.load(WebcamIntrinsicsTable::getDefaultPath())
						   && table.findForDevicePath(config->camera(0).video.devicePath, m_lensFrameWidth,
													  m_lensFrameHeight, *m_lensTableMatch);
		if (m_bLensTableMatch)
			m_lensChoice= eLensChoice::Table;
	}

	ImGui::PushTextWrapPos(k_promptWrapWidth);
	ImGui::TextUnformatted(locText("setupFlow.lensPrompt"));
	ImGui::Spacing();

	int choice= (int)m_lensChoice;
	if (m_bLensTableMatch)
	{
		const std::string tableLabel=
			locFormat("setupFlow.lensTableRadioFmt", m_lensTableMatch->cameraName.c_str()) + "###lensTableRadio";
		ImGui::RadioButton(tableLabel.c_str(), &choice, (int)eLensChoice::Table);
	}
	ImGui::RadioButton(locLabel("intrinsicsWizard.patternPhoneRadio"), &choice, (int)eLensChoice::Phone);
	ImGui::RadioButton(locLabel("intrinsicsWizard.patternPrintedRadio"), &choice, (int)eLensChoice::Printed);
	ImGui::RadioButton(locLabel("setupFlow.lensSkipRadio"), &choice, (int)eLensChoice::Skip);
	m_lensChoice= (eLensChoice)choice;
	ImGui::Separator();

	bool bValid= true;
	switch (m_lensChoice)
	{
		case eLensChoice::Table:
		{
			// Across the diagonal, the angle the Skip choice asks for and a
			// camera's box quotes, so the two read as the same kind of number
			const double halfDiagonal= 0.5 * std::sqrt((double)m_lensFrameWidth * m_lensFrameWidth
													   + (double)m_lensFrameHeight * m_lensFrameHeight);
			const double diagonalFovDegrees= 2.0 * glm::degrees(std::atan(
													   halfDiagonal / m_lensTableMatch->intrinsics.distorted_camera_matrix.x0));
			ImGui::Text(locText("setupFlow.lensTableDescriptionFmt"), diagonalFovDegrees);
			break;
		}

		case eLensChoice::Phone:
			m_patternPrompt->drawPhoneInstructions();
			break;

		case eLensChoice::Printed:
			ImGui::TextUnformatted(locText("setupFlow.charucoPrintPrompt"));
			ImGui::Spacing();

			ImGui::InputInt(locLabel("setupFlow.boardColumnsLabel"), &m_boardCols);
			ImGui::InputInt(locLabel("setupFlow.boardRowsLabel"), &m_boardRows);
			ImGui::InputFloat(locLabel("setupFlow.blackSquareSizeMmLabel"), &m_boardSquareLengthMM, 0.f, 0.f,
							  "%.2f");
			ImGui::InputFloat(locLabel("setupFlow.markerSizeMmLabel"), &m_boardMarkerLengthMM, 0.f, 0.f, "%.2f");

			if (ImGui::Button(locLabel("setupFlow.printBoardButton"), ImVec2(-1, 0)))
			{
				exportAndOpenCharucoBoard(m_boardCols, m_boardRows, m_boardSquareLengthMM, m_boardMarkerLengthMM,
										  eCharucoDictionaryType::DICT_6X6);
			}

			bValid= m_boardCols >= 2 && m_boardRows >= 2 && m_boardMarkerLengthMM > 0.f
					&& m_boardSquareLengthMM > m_boardMarkerLengthMM;
			if (!bValid)
				ImGui::TextColored(k_colorWait, "%s", locText("setupFlow.charucoValidationWarning"));
			break;

		case eLensChoice::Skip:
			ImGui::TextUnformatted(locText("setupFlow.lensSkipDescription"));
			ImGui::Spacing();
			ImGui::SetNextItemWidth(120.f);
			ImGui::InputFloat(locLabel("setupFlow.lensDiagonalFovLabel"), &m_nominalDiagonalFovDegrees, 0.f, 0.f,
							  "%.1f");

			if (m_nominalDiagonalFovDegrees < 30.f || m_nominalDiagonalFovDegrees > 170.f)
			{
				bValid= false;
				ImGui::TextColored(k_colorWait, "%s", locText("setupFlow.lensFovRangeWarning"));
			}
			else if (!m_bLensTableChecked)
			{
				// The pinhole needs the frame size
				bValid= false;
				ImGui::TextColored(k_colorWait, "%s", locText("setupFlow.lensNoVideoWarning"));
			}
			break;
	}
	ImGui::PopTextWrapPos();

	ImGui::Separator();
	ImGui::BeginDisabled(!bValid);
	if (ImGui::Button(locLabel("common.continueLabel"), ImVec2(120, 0)))
	{
		IntrinsicsConfig& intrinsics= config->camera(0).intrinsics;
		bool bApplied= true;
		switch (m_lensChoice)
		{
			case eLensChoice::Table:
				intrinsics.intrinsics= m_lensTableMatch->intrinsics;
				intrinsics.source= eIntrinsicsSource::Table;
				intrinsics.reprojectionError= 0.0;
				intrinsics.present= true;
				break;

			case eLensChoice::Skip:
				bApplied= createNominalMonoIntrinsics(m_lensFrameWidth, m_lensFrameHeight,
													  (double)m_nominalDiagonalFovDegrees, intrinsics.intrinsics);
				intrinsics.source= eIntrinsicsSource::Nominal;
				intrinsics.reprojectionError= 0.0;
				intrinsics.present= bApplied;
				break;

			case eLensChoice::Phone:
				config->intrinsicsPattern= eIntrinsicsPattern::PhoneChessboard;
				break;

			case eLensChoice::Printed:
				config->intrinsicsPattern= eIntrinsicsPattern::PrintedCharuco;
				config->charucoBoard.cols= m_boardCols;
				config->charucoBoard.rows= m_boardRows;
				config->charucoBoard.squareLengthMM= m_boardSquareLengthMM;
				config->charucoBoard.markerLengthMM= m_boardMarkerLengthMM;
				break;
		}

		if (bApplied)
		{
			config->markDirty();
			ImGui::CloseCurrentPopup();
			advanceFrom(stepCompletedByLensChoice(m_lensChoice));
		}
	}
	ImGui::EndDisabled();
	ImGui::SameLine();
	if (ImGui::Button(locLabel("common.cancel"), ImVec2(120, 0)))
	{
		ImGui::CloseCurrentPopup();
		enterConfirmCancel();
	}
	ImGui::EndPopup();
}

void SetupFlow::updateCharucoPrintPrompt()
{
	// One front camera can go without a calibration, so its step offers more
	if (m_trackingSetup == eTrackingSetup::SingleFront)
	{
		updateLensPrompt();
		return;
	}

	if (!beginCenteredModal(locWindowTitle("windows.modalPrintIntrinsicsBoard")))
		return;

	ImGui::PushTextWrapPos(k_promptWrapWidth);
	ImGui::TextUnformatted(locText("setupFlow.lensPatternPrompt"));
	ImGui::Spacing();
	m_patternPrompt->drawPatternChoice(m_intrinsicsPattern);
	ImGui::Separator();

	const bool bPhone= m_intrinsicsPattern == eIntrinsicsPattern::PhoneChessboard;
	const bool bParamsValid= bPhone || (m_boardCols >= 2 && m_boardRows >= 2 && m_boardMarkerLengthMM > 0.f &&
										m_boardSquareLengthMM > m_boardMarkerLengthMM);
	if (bPhone)
	{
		m_patternPrompt->drawPhoneInstructions();
	}
	else
	{
		ImGui::TextUnformatted(locText("setupFlow.charucoPrintPrompt"));
		ImGui::Spacing();

		ImGui::InputInt(locLabel("setupFlow.boardColumnsLabel"), &m_boardCols);
		ImGui::InputInt(locLabel("setupFlow.boardRowsLabel"), &m_boardRows);
		ImGui::InputFloat(locLabel("setupFlow.blackSquareSizeMmLabel"), &m_boardSquareLengthMM, 0.f, 0.f, "%.2f");
		ImGui::InputFloat(locLabel("setupFlow.markerSizeMmLabel"), &m_boardMarkerLengthMM, 0.f, 0.f, "%.2f");

		if (ImGui::Button(locLabel("setupFlow.printBoardButton"), ImVec2(-1, 0)))
		{
			exportAndOpenCharucoBoard(m_boardCols, m_boardRows, m_boardSquareLengthMM, m_boardMarkerLengthMM,
									  eCharucoDictionaryType::DICT_6X6);
		}

		if (!bParamsValid)
			ImGui::TextColored(k_colorWait, "%s", locText("setupFlow.charucoValidationWarning"));
	}
	ImGui::PopTextWrapPos();

	ImGui::Separator();
	ImGui::BeginDisabled(!bParamsValid);
	if (ImGui::Button(locLabel("common.continueLabel"), ImVec2(120, 0)))
	{
		AppConfig* config= m_app->getConfig();
		config->intrinsicsPattern= m_intrinsicsPattern;
		config->charucoBoard.cols= m_boardCols;
		config->charucoBoard.rows= m_boardRows;
		config->charucoBoard.squareLengthMM= m_boardSquareLengthMM;
		config->charucoBoard.markerLengthMM= m_boardMarkerLengthMM;
		config->markDirty();
		ImGui::CloseCurrentPopup();
		advanceFrom(eStep::CharucoPrint);
	}
	ImGui::EndDisabled();
	ImGui::SameLine();
	if (ImGui::Button(locLabel("common.cancel"), ImVec2(120, 0)))
	{
		ImGui::CloseCurrentPopup();
		enterConfirmCancel();
	}
	ImGui::EndPopup();
}

void SetupFlow::updateArucoPrintPrompt()
{
	if (!beginCenteredModal(locWindowTitle("windows.modalPrintExtrinsicsMarker")))
		return;

	ImGui::PushTextWrapPos(k_promptWrapWidth);
	ImGui::TextUnformatted(locText("setupFlow.arucoPrintPrompt"));
	ImGui::PopTextWrapPos();
	ImGui::Spacing();

	ImGui::InputFloat(locLabel("setupFlow.markerSizeMmLabel"), &m_arucoMarkerLengthMM, 0.f, 0.f, "%.2f");

	AppConfig* config= m_app->getConfig();
	if (ImGui::Button(locLabel("setupFlow.printMarkerButton"), ImVec2(-1, 0)))
	{
		exportAndOpenArucoMarker(config->camera(0).extrinsics.markerId,
								 eCharucoDictionaryType::DICT_6X6, m_arucoMarkerLengthMM);
	}

	const bool bParamsValid= m_arucoMarkerLengthMM > 0.f;
	ImGui::Separator();
	ImGui::BeginDisabled(!bParamsValid);
	if (ImGui::Button(locLabel("common.continueLabel"), ImVec2(120, 0)))
	{
		// The extrinsics wizard seeds its marker params from camera 0, but the
		// length is written everywhere so a per-camera read stays consistent
		for (size_t cameraIndex= 0; cameraIndex < config->cameraCount(); ++cameraIndex)
			config->camera(cameraIndex).extrinsics.markerLengthMM= m_arucoMarkerLengthMM;
		config->markDirty();
		ImGui::CloseCurrentPopup();
		advanceFrom(eStep::ArucoPrint);
	}
	ImGui::EndDisabled();
	ImGui::SameLine();
	if (ImGui::Button(locLabel("common.cancel"), ImVec2(120, 0)))
	{
		ImGui::CloseCurrentPopup();
		enterConfirmCancel();
	}
	ImGui::EndPopup();
}

void SetupFlow::updateHandednessCheckPrompt()
{
	if (!beginCenteredModal(locWindowTitle("windows.modalHandednessCheck")))
		return;

	ImGui::PushTextWrapPos(k_promptWrapWidth);
	ImGui::TextUnformatted(locText("setupFlow.handednessPrompt"));
	ImGui::PopTextWrapPos();
	ImGui::Spacing();

	// The body model labels a wrist by the arm it ends, so it is the
	// reference: slots that sit on the opposite wrists carry the wrong side,
	// and the flip setting is switched to match, once. A swap still reported
	// well after the switch is left to the user.
	const FrontCameraRetarget::SolveState& state= m_mainWindow->getLatestFrontCameraState();
	if (state.arms[0].bHandSeen && state.arms[1].bHandSeen && !state.bHandednessSwapped)
		m_bHandednessMatched= true;
	if (m_bHandednessFlipApplied)
		m_handednessFlipAgeSeconds+= ImGui::GetIO().DeltaTime;
	if (state.bHandednessSwapped && !m_bHandednessFlipApplied)
	{
		AppConfig* config= m_app->getConfig();
		config->tracking.flipHandedness= !config->tracking.flipHandedness;
		config->markDirty();
		m_app->getVisionThread()->requestConfigRefresh();
		m_bHandednessFlipApplied= true;
		m_handednessFlipAgeSeconds= 0.f;
	}

	ImGui::PushTextWrapPos(k_promptWrapWidth);
	if (m_bHandednessFlipApplied)
		ImGui::TextColored(k_colorGood, "%s", locText("setupFlow.handednessSwitched"));
	if (state.bHandednessSwapped && m_handednessFlipAgeSeconds > k_handednessSettleSeconds)
		ImGui::TextColored(k_colorWait, "%s", locText("setupFlow.handednessSwapped"));
	else if (m_bHandednessMatched)
		ImGui::TextColored(k_colorGood, "%s", locText("setupFlow.handednessMatch"));
	else
		ImGui::TextColored(k_colorWait, "%s", locText("setupFlow.handednessWaiting"));
	ImGui::PopTextWrapPos();

	ImGui::Separator();
	ImGui::BeginDisabled(!m_bHandednessMatched);
	if (ImGui::Button(locLabel("common.next"), ImVec2(120, 0)))
	{
		ImGui::CloseCurrentPopup();
		advanceFrom(eStep::HandednessCheck);
	}
	ImGui::EndDisabled();
	ImGui::SameLine();
	if (ImGui::Button(locLabel("common.skip"), ImVec2(120, 0)))
	{
		ImGui::CloseCurrentPopup();
		advanceFrom(eStep::HandednessCheck);
	}
	ImGui::SameLine();
	if (ImGui::Button(locLabel("common.cancel"), ImVec2(120, 0)))
	{
		ImGui::CloseCurrentPopup();
		enterConfirmCancel();
	}
	ImGui::EndPopup();
}

void SetupFlow::updateNeutralCapturePrompt()
{
	if (!beginCenteredModal(locWindowTitle("windows.modalNeutralCapture")))
		return;

	AppConfig* config= m_app->getConfig();
	VisionThread* visionThread= m_app->getVisionThread();
	FrontCameraConfig& frontCamera= config->frontCamera;

	ImGui::PushTextWrapPos(k_promptWrapWidth);
	ImGui::TextUnformatted(locText("setupFlow.neutralPrompt"));
	ImGui::PopTextWrapPos();
	ImGui::Spacing();

	// The capture needs a solved torso, which the window's copy of the
	// thread's output shows: the front-camera pose exists once the solver runs on
	// the avatar, the body observation once the camera sees the user
	const bool bTracking= m_mainWindow->getLatestFrontCameraPose().valid && m_mainWindow->getLatestFused().body.valid;
	ImGui::TextColored(bTracking ? k_colorGood : k_colorWait, "%s",
					   locText(bTracking ? "setupFlow.neutralTrackingReady" : "setupFlow.neutralTrackingWaiting"));

	bool bChanged= ImGui::SliderFloat(locLabel("trackingPanel.frontCameraTilt"), &frontCamera.cameraTiltDegrees, -30.f,
									  60.f, locText("trackingPanel.frontCameraTiltFmt"));
	ImGui::SetItemTooltip("%s", locText("trackingPanel.frontCameraTiltTooltip"));

	ImGui::BeginDisabled(m_neutralCapture.isCountingDown() || !bTracking);
	const char* captureKey= frontCamera.neutralPresent ? "setupFlow.neutralRecaptureButton" : "setupFlow.neutralCaptureButton";
	if (ImGui::Button(locLabel(captureKey), ImVec2(-1, 0)))
		m_neutralCapture.start();
	ImGui::EndDisabled();

	bChanged|= m_neutralCapture.update(ImGui::GetIO().DeltaTime, visionThread, config);
	if (m_neutralCapture.isCountingDown())
	{
		ImGui::TextColored(k_colorWait, locText("trackingPanel.frontCameraCountdownFmt"),
						   (int)ceilf(m_neutralCapture.getRemainingSeconds()));
		ImGui::ProgressBar(1.f - m_neutralCapture.getRemainingSeconds() / NeutralCaptureControl::k_countdownSeconds,
						   ImVec2(-1, 4), "");
	}

	m_neutralCapture.drawStatus(frontCamera);

	if (bChanged)
	{
		config->markDirty();
		visionThread->requestConfigRefresh();
	}

	ImGui::Separator();
	ImGui::BeginDisabled(!frontCamera.neutralPresent);
	if (ImGui::Button(locLabel("setupFlow.neutralFinishButton"), ImVec2(120, 0)))
	{
		ImGui::CloseCurrentPopup();
		advanceFrom(eStep::NeutralCapture);
	}
	ImGui::EndDisabled();
	ImGui::SameLine();
	if (ImGui::Button(locLabel("common.cancel"), ImVec2(120, 0)))
	{
		ImGui::CloseCurrentPopup();
		enterConfirmCancel();
	}
	ImGui::EndPopup();
}

void SetupFlow::updateConfirmCancelPrompt()
{
	if (!beginCenteredModal(locWindowTitle("windows.modalCancelSetup")))
		return;

	ImGui::PushTextWrapPos(k_promptWrapWidth);
	ImGui::TextUnformatted(locText("setupFlow.confirmCancelPrompt"));
	ImGui::PopTextWrapPos();

	ImGui::Separator();
	if (ImGui::Button(locLabel("setupFlow.continueSetupButton"), ImVec2(160, 0)))
	{
		ImGui::CloseCurrentPopup();
		m_step= m_stepBeforeConfirm;
		m_bWizardLaunched= false; // re-enter the wizard the user backed out of
	}
	ImGui::SameLine();
	if (ImGui::Button(locLabel("setupFlow.deleteProjectButton"), ImVec2(140, 0)))
	{
		ImGui::CloseCurrentPopup();
		requestDiscardProject();
	}
	ImGui::EndPopup();
}

void SetupFlow::updateRunningWizardStep()
{
	if (!m_bWizardLaunched)
	{
		switch (m_step)
		{
			case eStep::IntrinsicsRunning:
				m_wizards.intrinsics->enter(m_intrinsicsCameraIndex);
				break;
			case eStep::ExtrinsicsRunning:
				m_wizards.extrinsics->enter();
				break;
			case eStep::HandCalibRunning:
				m_wizards.hand->enter();
				break;
			case eStep::MountingRunning:
				m_wizards.mounting->enter();
				break;
			case eStep::BodyCalibRunning:
				m_wizards.body->enter();
				break;
			default:
				break;
		}
		m_bWizardLaunched= true;
		return;
	}

	bool bWizardActive= false;
	eWizardResult result= eWizardResult::None;
	switch (m_step)
	{
		case eStep::IntrinsicsRunning:
			bWizardActive= m_wizards.intrinsics->isActive();
			result= m_wizards.intrinsics->getResult();
			break;
		case eStep::ExtrinsicsRunning:
			bWizardActive= m_wizards.extrinsics->isActive();
			result= m_wizards.extrinsics->getResult();
			break;
		case eStep::HandCalibRunning:
			bWizardActive= m_wizards.hand->isActive();
			result= m_wizards.hand->getResult();
			break;
		case eStep::MountingRunning:
			bWizardActive= m_wizards.mounting->isActive();
			result= m_wizards.mounting->getResult();
			break;
		case eStep::BodyCalibRunning:
			bWizardActive= m_wizards.body->isActive();
			result= m_wizards.body->getResult();
			break;
		default:
			break;
	}

	if (bWizardActive)
		return;

	if (result != eWizardResult::Completed)
	{
		enterConfirmCancel();
		return;
	}

	if (m_step == eStep::IntrinsicsRunning)
	{
		++m_intrinsicsCameraIndex;
		if (m_intrinsicsCameraIndex < (int)m_app->getConfig()->cameraCount())
		{
			m_bWizardLaunched= false; // same step, next camera
			return;
		}
	}
	advanceFrom(m_step);
}
