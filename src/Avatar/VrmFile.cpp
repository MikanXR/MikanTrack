#include "VrmLoader.h"

// The loader's reach into the system: the file read, the image decode and the
// file's hash. The parse they feed names none of them.

#include <cstring>
#include <fstream>

#include "HashUtils.h"
#include "opencv2/core.hpp"
#include "opencv2/imgcodecs.hpp"
#include "opencv2/imgproc.hpp"

#include "Logger.h"
#include "PathUtils.h"

namespace
{
constexpr const char* k_logLabel= "VrmLoader";

bool decodeImage(const uint8_t* bytes, size_t byteCount, AvatarImage& outImage)
{
	const cv::Mat encoded(1, (int)byteCount, CV_8UC1, const_cast<uint8_t*>(bytes));
	cv::Mat decoded= cv::imdecode(encoded, cv::IMREAD_UNCHANGED);
	if (decoded.empty())
		return false;

	// To 8 bits per channel, then to RGBA. imdecode delivers BGR order.
	if (decoded.depth() == CV_16U)
		decoded.convertTo(decoded, CV_8U, 1.0 / 257.0);
	else if (decoded.depth() != CV_8U)
		decoded.convertTo(decoded, CV_8U);

	cv::Mat rgba;
	switch (decoded.channels())
	{
	case 1: cv::cvtColor(decoded, rgba, cv::COLOR_GRAY2RGBA); break;
	case 3: cv::cvtColor(decoded, rgba, cv::COLOR_BGR2RGBA); break;
	case 4: cv::cvtColor(decoded, rgba, cv::COLOR_BGRA2RGBA); break;
	default: return false;
	}

	outImage.width= rgba.cols;
	outImage.height= rgba.rows;
	outImage.rgba.resize((size_t)rgba.cols * rgba.rows * 4);
	for (int row= 0; row < rgba.rows; ++row)
		std::memcpy(outImage.rgba.data() + (size_t)row * rgba.cols * 4, rgba.ptr(row), (size_t)rgba.cols * 4);
	return true;
}
} // namespace

namespace VrmLoader
{
std::string sha256Hex(const uint8_t* bytes, size_t byteCount)
{
	return HashUtils::sha256Bytes(bytes, byteCount);
}

LoadResult loadMemory(const uint8_t* bytes, size_t byteCount)
{
	LoadResult result= parse(bytes, byteCount, &decodeImage);
	if (result.model != nullptr)
		result.model->sha256Hex= sha256Hex(bytes, byteCount);
	return result;
}

LoadResult loadFile(const std::filesystem::path& path)
{
	LoadResult result;

	std::ifstream file(path, std::ios::binary);
	if (!file)
	{
		result.error= "Cannot open " + PathUtils::pathToUtf8(path);
		return result;
	}
	std::vector<uint8_t> bytes((std::istreambuf_iterator<char>(file)), std::istreambuf_iterator<char>());
	if (bytes.empty())
	{
		result.error= "Empty file " + PathUtils::pathToUtf8(path);
		return result;
	}

	result= loadMemory(bytes.data(), bytes.size());
	if (result.model != nullptr)
	{
		result.model->sourcePath= PathUtils::pathToUtf8(path);
		MIKAN_LOG_INFO(k_logLabel) << "Loaded " << versionName(result.model->version) << " '"
								   << result.model->meta.name << "' from " << PathUtils::pathToUtf8(path) << " (" << result.model->nodes.size()
								   << " nodes, " << result.model->skins.size() << " skins, "
								   << result.model->triangleCount() << " triangles, " << result.model->images.size()
								   << " images)";
	}
	else
	{
		MIKAN_LOG_ERROR(k_logLabel) << "Failed to load " << PathUtils::pathToUtf8(path) << ": " << result.error;
	}
	return result;
}
} // namespace VrmLoader
