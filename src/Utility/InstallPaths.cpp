#include "InstallPaths.h"

#include "PathUtils.h"

#include <cstdlib>
#include <system_error>

namespace
{
const char* k_appFolderName= "MikanTrack";

#if defined(__APPLE__)
// The Contents folder of the application bundle the executable is in, or an empty path
std::filesystem::path getBundleContentsDirectory()
{
	// <name>.app/Contents/MacOS/<executable>
	const std::filesystem::path programsDir= PathUtils::getModulePath();
	const std::filesystem::path contentsDir= programsDir.parent_path();
	if (programsDir.filename() != "MacOS" || contentsDir.filename() != "Contents"
		|| contentsDir.parent_path().extension() != ".app")
	{
		return std::filesystem::path();
	}

	return contentsDir;
}

// A folder of this app under the user's Library, created if it is missing
std::filesystem::path getUserLibraryDirectory(const char* libraryFolderName)
{
	const char* home= std::getenv("HOME");
	const std::filesystem::path directory=
		std::filesystem::path(home != nullptr ? home : "/") / "Library" / libraryFolderName / k_appFolderName;
	std::error_code errorCode;
	std::filesystem::create_directories(directory, errorCode);

	return directory;
}
#endif
} // namespace

namespace InstallPaths
{
bool isInAppBundle()
{
#if defined(__APPLE__)
	return !getBundleContentsDirectory().empty();
#else
	return false;
#endif
}

std::filesystem::path getDataDirectory()
{
#if defined(__APPLE__)
	const std::filesystem::path contentsDir= getBundleContentsDirectory();
	if (!contentsDir.empty())
		return contentsDir / "Resources";
#endif

	return PathUtils::getModulePath();
}

void enterDataDirectory()
{
	if (!isInAppBundle())
		return;

	std::error_code errorCode;
	std::filesystem::current_path(getDataDirectory(), errorCode);
}

std::string makeLogFilePath(const std::string& fileName)
{
#if defined(__APPLE__)
	if (isInAppBundle())
		return (getUserLibraryDirectory("Logs") / fileName).string();
#endif

	return fileName;
}

std::string makeStateFilePath(const std::string& fileName)
{
#if defined(__APPLE__)
	if (isInAppBundle())
		return (getUserLibraryDirectory("Application Support") / fileName).string();
#endif

	return fileName;
}

std::filesystem::path getExportDirectory(const std::string& subfolderName)
{
#if defined(__APPLE__)
	if (isInAppBundle())
		return getUserLibraryDirectory("Caches") / subfolderName;
#endif

	return PathUtils::getResourceDirectory() / subfolderName;
}
}; // namespace InstallPaths
