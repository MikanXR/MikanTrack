#pragma once

#include <filesystem>
#include <string>

// Where an installed MikanTrack keeps what it ships and what it writes. On Windows and Linux
// everything sits in the executable's folder, which is the working directory the app is
// started from. A macOS application bundle is started from no useful working directory and
// must not be written into, since a change inside it breaks its signature.
namespace InstallPaths
{
// Whether the executable is inside a macOS application bundle
bool isInAppBundle();

// The folder that holds the shipped models and resources folders: the executable's folder,
// or Contents/Resources of the application bundle
std::filesystem::path getDataDirectory();

// Makes the data directory the working directory for an executable in an application
// bundle, so the relative model and resource paths resolve as they do on the other
// platforms. Does nothing outside a bundle.
void enterDataDirectory();

// The path a log file of the given name is written to: the name alone, which is the working
// directory, or the user's Logs folder for an executable in an application bundle
std::string makeLogFilePath(const std::string& fileName);

// The path a file of the given name that holds the app's own state is written to, the
// window layout for one: the name alone, which is the working directory, or the user's
// Application Support folder for an executable in an application bundle
std::string makeStateFilePath(const std::string& fileName);

// The folder a file the app writes for the user to open goes in: the given subfolder of the
// resources folder, or of the user's Caches folder for an executable in an application bundle
std::filesystem::path getExportDirectory(const std::string& subfolderName);
}; // namespace InstallPaths
