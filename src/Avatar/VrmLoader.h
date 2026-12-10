#pragma once

#include <cstdint>
#include <filesystem>
#include <memory>
#include <string>
#include <vector>

#include "AvatarTypes.h"

// Reads a VRM file (glTF 2.0 binary plus the VRM 0.x "VRM" or VRM 1.0
// "VRMC_vrm" extension) into an AvatarModel. Pure CPU work: no GL, no app
// state, so a self test can run it on an in-memory file and a headless tool on
// a path. The glTF core goes through cgltf; the VRM extension JSON is read
// directly for the subset the app uses (humanoid map, meta, the MToon
// material fields).
namespace VrmLoader
{
struct LoadResult
{
	std::shared_ptr<AvatarModel> model; // null on failure
	std::string error;                  // human-readable, empty on success
	std::vector<std::string> warnings;  // non-fatal oddities, also logged
};

// Turns one encoded image of the file (PNG or JPEG bytes) into RGBA8, or
// returns false when it cannot
using ImageDecoder= bool (*)(const uint8_t* bytes, size_t byteCount, AvatarImage& outImage);

// Reads the bytes of a .vrm/.glb file into a model, decoding its images
// through decodeImage. With no decoder every image is a white placeholder,
// which is what a caller that solves on the avatar and never draws it wants.
// Sets neither the model's hash nor its path. External buffer or image URIs
// cannot be resolved here and fail the load: VRM files embed everything in
// the GLB.
LoadResult parse(const uint8_t* bytes, size_t byteCount, ImageDecoder decodeImage);

// Loads from a file on disk. The path is remembered on the model (UTF-8).
LoadResult loadFile(const std::filesystem::path& path);

// Loads from the bytes of a .vrm/.glb file already in memory, with its
// images decoded and its hash taken. The file loader goes through it.
LoadResult loadMemory(const uint8_t* bytes, size_t byteCount);

// Lowercase hex SHA-256 (64 characters) of a byte range
std::string sha256Hex(const uint8_t* bytes, size_t byteCount);

// Human-readable name of a VRM generation ("VRM 0.x" / "VRM 1.0")
const char* versionName(eVrmVersion version);
} // namespace VrmLoader
