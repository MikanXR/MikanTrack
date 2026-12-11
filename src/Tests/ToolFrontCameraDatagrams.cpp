#include "TestCommon.h"

#include <cstring>
#include <fstream>

#include "AvatarRig.h"
#include "AvatarSkeleton.h"
#include "FrameRecorder.h"
#include "FrontCameraTracker.h"
#include "PathUtils.h"
#include "TrackingRecording.h"
#include "TrackingReplay.h"
#include "VrmLoader.h"

// Writes the VMC datagrams the front-camera tracker makes of a take's raw
// frames: every stage live on the frame (the hand models, the whole-body
// model, the lift, the webcam face, the retarget, the encoding), none of it
// read from the recording. The take gives the project, the frames and their
// times. The file is what another build of the tracker is compared against
// on the same frames.
//
//   --front-camera-datagrams <recording.jsonl> <out.bin> [cameraIndex] [vrm=<file.vrm>] [model=<file.onnx>]
//       [ep=gpu|cpu]
//
// The camera given (the first with body pose by default) becomes the front
// camera. vrm names the avatar in place of the recorded one. model names the
// whole-body model file in the models folder in place of the tracker's own.
// ep stands in for the recorded execution provider. The avatar file is not
// announced, so the time message is the only one that carries the run's
// clock: two runs of one build differ in it alone.
//
// The file, little endian: the bytes "MTDG", a uint32 version of 1, then one
// record per raw frame: int64 the camera's frame index, float64 the frame's
// time in milliseconds, uint32 the datagram count, and per datagram a uint32
// byte count and the bytes.
namespace
{
constexpr const char* kTag= "front-camera-datagrams";
constexpr uint32_t kFileVersion= 1;

template <typename t_value>
void writeValue(std::ofstream& file, const t_value& value)
{
	file.write(reinterpret_cast<const char*>(&value), sizeof(value));
}

int runFrontCameraDatagramsTool(const TestArgs& args)
{
	std::string recordingPath;
	std::string outPathArg;
	std::string vrmArg;
	std::string modelArg;
	std::string epArg;
	int requestedCamera= -1;
	for (const std::string& arg : args)
	{
		if (arg.rfind("vrm=", 0) == 0)
			vrmArg= arg.substr(4);
		else if (arg.rfind("model=", 0) == 0)
			modelArg= arg.substr(6);
		else if (arg.rfind("ep=", 0) == 0)
			epArg= arg.substr(3);
		else if (recordingPath.empty())
			recordingPath= arg;
		else if (outPathArg.empty())
			outPathArg= arg;
		else
			requestedCamera= atoi(arg.c_str());
	}
	if (recordingPath.empty() || outPathArg.empty())
	{
		MIKAN_LOG_ERROR(kTag) << "Usage: --front-camera-datagrams <recording.jsonl> <out.bin> [cameraIndex] "
								 "[vrm=<file.vrm>] [model=<file.onnx>] [ep=gpu|cpu]";
		return 1;
	}

	TrackingReplay replay;
	std::string error;
	if (!replay.load(recordingPath, error))
	{
		MIKAN_LOG_ERROR(kTag) << recordingPath << ": load failed: " << error;
		return 1;
	}
	// The recorded project as a front-camera project on the camera
	AppConfig config= replay.getRecordedConfig();
	int cameraIndex= requestedCamera;
	for (int index= 0; cameraIndex < 0 && index < (int)config.cameraCount(); ++index)
	{
		if (getBodyPoseBackend(config, index).has_value())
			cameraIndex= index;
	}
	if (cameraIndex < 0 || cameraIndex >= (int)config.cameraCount() || !config.camera(cameraIndex).intrinsics.present)
	{
		MIKAN_LOG_ERROR(kTag) << recordingPath << ": no camera with intrinsics to track from; pass a cameraIndex";
		return 1;
	}
	config.frontCamera.enabled= true;
	config.frontCamera.cameraIndex= cameraIndex;
	if (!epArg.empty())
		config.tracking.onnxEp= epArg;
	if (!vrmArg.empty())
		config.avatar.modelPath= vrmArg;
	if (config.avatar.modelPath.empty())
	{
		MIKAN_LOG_ERROR(kTag) << recordingPath << ": the recorded config names no avatar; pass vrm=<file.vrm>";
		return 1;
	}
	const std::string frameDirectory= TrackingRecording::makeFrameDirectoryPath(recordingPath);
	if (!std::filesystem::exists(frameDirectory))
	{
		MIKAN_LOG_ERROR(kTag) << recordingPath << ": no raw frames beside the recording (" << frameDirectory << ")";
		return 1;
	}

	// The avatar through its rig sidecar
	const std::filesystem::path modelPath= PathUtils::utf8ToPath(config.avatar.modelPath);
	const VrmLoader::LoadResult loaded= VrmLoader::loadFile(modelPath);
	if (loaded.model == nullptr)
	{
		MIKAN_LOG_ERROR(kTag) << "Avatar load failed (" << modelPath << "): " << loaded.error;
		return 1;
	}
	FrontCameraTrackerAvatar avatar;
	avatar.rig= loadAvatarRig(modelPath);
	std::vector<std::string> rigWarnings;
	applyRigToModel(avatar.rig, *loaded.model, rigWarnings);
	for (const std::string& warning : rigWarnings)
		MIKAN_LOG_WARNING(kTag) << warning;
	avatar.model= loaded.model;
	avatar.skeleton= std::make_shared<AvatarSkeleton>(*loaded.model);
	for (const std::string& warning : avatar.skeleton->getWarnings())
		MIKAN_LOG_WARNING(kTag) << warning;

	FrontCameraTracker tracker;
	if (!tracker.startup(config, "models", modelArg))
		return 1;
	tracker.setAvatar(avatar);

	std::ofstream file(PathUtils::utf8ToPath(outPathArg), std::ios::binary);
	if (!file)
	{
		MIKAN_LOG_ERROR(kTag) << "Could not open " << outPathArg << " for writing";
		return 1;
	}
	file.write("MTDG", 4);
	writeValue(file, kFileVersion);

	int framesWritten= 0;
	int framesMissing= 0;
	int framesSolved= 0;
	int64_t datagramCount= 0;
	int64_t byteCount= 0;
	std::vector<std::vector<uint8_t>> packets;
	for (int frameIndex= 0; frameIndex < replay.getFrameCount(); ++frameIndex)
	{
		const TrackingReplay::ReplayFrame& frame= replay.getFrame(frameIndex);
		const RecordedCameraInput* fresh= nullptr;
		for (const RecordedCameraInput& candidate : frame.recorded->freshCameras)
		{
			if (candidate.cameraIndex == cameraIndex)
				fresh= &candidate;
		}
		if (fresh == nullptr)
			continue;
		const cv::Mat image= cv::imread(
			FrameRecorder::makeFramePath(frameDirectory, cameraIndex, fresh->frameIndex), cv::IMREAD_COLOR);
		if (image.empty())
		{
			framesMissing++;
			continue;
		}

		tracker.processFrame(image, fresh->timestampMs, packets);
		if (tracker.wasLastFrameSolved())
			framesSolved++;

		writeValue(file, (int64_t)fresh->frameIndex);
		writeValue(file, (double)fresh->timestampMs);
		writeValue(file, (uint32_t)packets.size());
		for (const std::vector<uint8_t>& packet : packets)
		{
			writeValue(file, (uint32_t)packet.size());
			file.write(reinterpret_cast<const char*>(packet.data()), (std::streamsize)packet.size());
			byteCount+= (int64_t)packet.size();
		}
		datagramCount+= (int64_t)packets.size();
		framesWritten++;
	}
	file.close();
	if (!file)
	{
		MIKAN_LOG_ERROR(kTag) << "Write failed: " << outPathArg;
		return 1;
	}

	MIKAN_LOG_INFO(kTag) << recordingPath << ": camera " << cameraIndex << ", " << framesWritten << " frames to "
						 << outPathArg << " (" << framesSolved << " solved by the front-camera retarget, "
						 << framesMissing << " raw frames missing), " << datagramCount << " datagrams, " << byteCount
						 << " bytes";
	return framesWritten > 0 ? 0 : 1;
}
} // namespace

MIKAN_REGISTER_TEST("--front-camera-datagrams",
					"Write the VMC datagrams the front-camera tracker makes of a take's raw frames "
					"(<recording.jsonl> <out.bin> [cameraIndex] [vrm=<file.vrm>] [model=<file.onnx>] [ep=gpu|cpu])",
					eTestCategory::Tool, runFrontCameraDatagramsTool);
