#include "StreamingSoftware.h"

#include <algorithm>
#include <cctype>
#include <iterator>

#if defined(_WIN32)
#include <windows.h>
#include <tlhelp32.h>
#elif defined(__APPLE__)
#include <libproc.h>
#include <vector>
#else
#include <filesystem>
#include <fstream>
#endif

namespace
{
struct StreamingProgram
{
	const char* exeName; // lower case
	const char* displayName;
};

// The process names each platform's process list reports
#if defined(_WIN32)
// Streamlabs Desktop runs its own launcher beside an obs64.exe of its own, so
// it is listed first and wins over the OBS name
const StreamingProgram k_streamingPrograms[]= {
	{"streamlabs obs.exe", "Streamlabs Desktop"},
	{"streamlabs desktop.exe", "Streamlabs Desktop"},
	{"obs64.exe", "OBS Studio"},
	{"obs32.exe", "OBS Studio"},
	{"obs.exe", "OBS Studio"},
};
#else
// The name in /proc/<pid>/comm on Linux, which is the executable's file name
// cut to 15 characters, and the name proc_name gives on macOS. Streamlabs
// Desktop has no Linux build.
const StreamingProgram k_streamingPrograms[]= {
	{"obs", "OBS Studio"},
};
#endif

constexpr std::chrono::milliseconds k_rescanInterval(2000);

// The table's index for an executable name, -1 for none
int findStreamingProgram(const std::string& exeName)
{
	std::string lowerName= exeName;
	std::transform(lowerName.begin(), lowerName.end(), lowerName.begin(),
				   [](unsigned char character) { return (char)std::tolower(character); });
	for (int programIndex= 0; programIndex < (int)std::size(k_streamingPrograms); ++programIndex)
	{
		if (lowerName == k_streamingPrograms[programIndex].exeName)
			return programIndex;
	}
	return -1;
}

#if defined(_WIN32)
std::string wideToUtf8(const wchar_t* wide)
{
	const int byteCount= WideCharToMultiByte(CP_UTF8, 0, wide, -1, nullptr, 0, nullptr, nullptr);
	if (byteCount <= 1)
		return std::string();
	std::string text((size_t)byteCount - 1, '\0');
	WideCharToMultiByte(CP_UTF8, 0, wide, -1, text.data(), byteCount, nullptr, nullptr);
	return text;
}

// The first table entry any running process matches, empty for none
std::string scanForStreamingProgram()
{
	const HANDLE snapshot= CreateToolhelp32Snapshot(TH32CS_SNAPPROCESS, 0);
	if (snapshot == INVALID_HANDLE_VALUE)
		return std::string();

	int bestProgram= -1;
	PROCESSENTRY32W entry{};
	entry.dwSize= sizeof(entry);
	if (Process32FirstW(snapshot, &entry))
	{
		do
		{
			const int programIndex= findStreamingProgram(wideToUtf8(entry.szExeFile));
			if (programIndex >= 0 && (bestProgram < 0 || programIndex < bestProgram))
				bestProgram= programIndex;
		} while (Process32NextW(snapshot, &entry));
	}
	CloseHandle(snapshot);

	return bestProgram >= 0 ? std::string(k_streamingPrograms[bestProgram].displayName) : std::string();
}
#elif defined(__APPLE__)
// The first table entry any running process matches, empty for none
std::string scanForStreamingProgram()
{
	// The count is of the moment it is asked, so the list is read with room
	// for processes started since
	const int pidCountEstimate= proc_listallpids(nullptr, 0);
	if (pidCountEstimate <= 0)
		return std::string();

	std::vector<pid_t> pids((size_t)pidCountEstimate + 64);
	const int pidCount= proc_listallpids(pids.data(), (int)(pids.size() * sizeof(pid_t)));
	if (pidCount <= 0)
		return std::string();

	int bestProgram= -1;
	for (int pidIndex= 0; pidIndex < pidCount && pidIndex < (int)pids.size(); ++pidIndex)
	{
		// A process that has exited since the listing has no name
		char processName[2 * MAXCOMLEN + 1]= {};
		if (proc_name(pids[pidIndex], processName, sizeof(processName)) <= 0)
			continue;

		const int programIndex= findStreamingProgram(processName);
		if (programIndex >= 0 && (bestProgram < 0 || programIndex < bestProgram))
			bestProgram= programIndex;
	}

	return bestProgram >= 0 ? std::string(k_streamingPrograms[bestProgram].displayName) : std::string();
}
#else
// The first table entry any running process matches, empty for none. Each
// numeric folder under /proc is a process, and its comm file holds its name.
std::string scanForStreamingProgram()
{
	int bestProgram= -1;
	std::error_code error;
	for (std::filesystem::directory_iterator entryIt("/proc", error), endIt; !error && entryIt != endIt;
		 entryIt.increment(error))
	{
		const std::string folderName= entryIt->path().filename().string();
		if (folderName.empty() ||
			!std::all_of(folderName.begin(), folderName.end(), [](unsigned char c) { return std::isdigit(c) != 0; }))
		{
			continue;
		}

		// A process that exits between the listing and the read leaves no file
		std::ifstream commFile(entryIt->path() / "comm");
		std::string processName;
		if (!commFile || !std::getline(commFile, processName))
			continue;

		const int programIndex= findStreamingProgram(processName);
		if (programIndex >= 0 && (bestProgram < 0 || programIndex < bestProgram))
			bestProgram= programIndex;
	}

	return bestProgram >= 0 ? std::string(k_streamingPrograms[bestProgram].displayName) : std::string();
}
#endif
} // namespace

const char* matchStreamingProcessName(const std::string& exeName)
{
	const int programIndex= findStreamingProgram(exeName);
	return programIndex >= 0 ? k_streamingPrograms[programIndex].displayName : nullptr;
}

const std::string& StreamingSoftwareWatch::poll()
{
	const std::chrono::steady_clock::time_point now= std::chrono::steady_clock::now();
	if (!m_bScanned || now - m_lastScanTime >= k_rescanInterval)
	{
		m_detectedName= scanForStreamingProgram();
		m_lastScanTime= now;
		m_bScanned= true;
	}
	return m_detectedName;
}
