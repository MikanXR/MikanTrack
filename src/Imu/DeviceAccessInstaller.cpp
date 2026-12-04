#include "DeviceAccessInstaller.h"

#include <filesystem>

#include "Logger.h"
#include "PathUtils.h"

#if defined(__linux__)
#include <cerrno>

#include <spawn.h>
#include <sys/wait.h>
#include <unistd.h>

extern char** environ;
#endif

namespace
{
// The three steps, shared by the privileged script and the manual commands
// so the two cannot disagree. The first takes the rule file and then the
// installed path.
const char* k_copyRuleCommand= "install -m 0644";
const char* k_reloadRulesCommand= "udevadm control --reload";
const char* k_triggerHidrawCommand= "udevadm trigger --settle --subsystem-match=hidraw";

// The script's own exit codes for a failed step, clear of pkexec's 126 and
// 127, so those two only ever mean what pkexec says they mean
constexpr int k_copyFailedExitCode= 3;
constexpr int k_reloadFailedExitCode= 4;
constexpr int k_triggerFailedExitCode= 5;

// A word a POSIX shell reads back as exactly text
std::string shellQuote(const std::string& text)
{
	std::string quoted= "'";
	for (const char character : text)
	{
		if (character == '\'')
			quoted+= "'\\''";
		else
			quoted+= character;
	}
	quoted+= "'";
	return quoted;
}
} // namespace

std::string DeviceAccessInstaller::getRuleFilePath()
{
	const std::filesystem::path rulePath=
		PathUtils::getResourceDirectory() / "linux" / "70-mikantrack-joycon.rules";
	std::error_code error;
	const std::filesystem::path absolutePath= std::filesystem::absolute(rulePath, error);
	return (error ? rulePath : absolutePath).string();
}

std::vector<std::string> DeviceAccessInstaller::buildPkexecArguments(const std::string& ruleFilePath)
{
	const std::string script= std::string(k_copyRuleCommand) + " \"$1\" " + k_installedRulePath + " || exit " +
							  std::to_string(k_copyFailedExitCode) + "; " + k_reloadRulesCommand + " || exit " +
							  std::to_string(k_reloadFailedExitCode) + "; " + k_triggerHidrawCommand + " || exit " +
							  std::to_string(k_triggerFailedExitCode);

	// The internal agent would ask for the password on the terminal the app
	// was started from, which nobody watches; without a desktop agent pkexec
	// fails instead, and the manual commands are shown
	return {"pkexec", "--disable-internal-agent", "/bin/sh", "-c", script, "sh", ruleFilePath};
}

std::string DeviceAccessInstaller::buildManualCommands(const std::string& ruleFilePath)
{
	return std::string("sudo ") + k_copyRuleCommand + " " + shellQuote(ruleFilePath) + " " + k_installedRulePath +
		   "\nsudo " + k_reloadRulesCommand + "\nsudo " + k_triggerHidrawCommand + "\n";
}

eDeviceAccessResult DeviceAccessInstaller::resultFromExit(bool bExited, int exitCode)
{
	if (!bExited)
		return eDeviceAccessResult::Failed;
	switch (exitCode)
	{
	case 0:
		return eDeviceAccessResult::Succeeded;
	case 126:
		return eDeviceAccessResult::Dismissed;
	case 127:
		return eDeviceAccessResult::NotAuthorized;
	default:
		return eDeviceAccessResult::Failed;
	}
}

const char* DeviceAccessInstaller::toString(eDeviceAccessResult result)
{
	switch (result)
	{
	case eDeviceAccessResult::None:
		return "none";
	case eDeviceAccessResult::Succeeded:
		return "succeeded";
	case eDeviceAccessResult::Dismissed:
		return "dismissed";
	case eDeviceAccessResult::NotAuthorized:
		return "notAuthorized";
	case eDeviceAccessResult::PkexecMissing:
		return "pkexecMissing";
	case eDeviceAccessResult::RuleFileMissing:
		return "ruleFileMissing";
	case eDeviceAccessResult::Failed:
		return "failed";
	}
	return "none";
}

void DeviceAccessInstaller::finish(eDeviceAccessResult result, int exitCode)
{
	m_lastResult= result;
	m_lastExitCode= exitCode;
	MIKAN_LOG_INFO("DeviceAccessInstaller")
		<< "Device access install finished: " << toString(result) << " (exit code " << exitCode << ")";
}

#if defined(__linux__)

bool DeviceAccessInstaller::isSupported()
{
	return true;
}

DeviceAccessInstaller::~DeviceAccessInstaller()
{
	// A pkexec still waiting on its prompt is left to finish on its own
	// rather than waited for, which would hold up the app's exit
	if (m_pid > 0)
		::waitpid(m_pid, nullptr, WNOHANG);
}

void DeviceAccessInstaller::start()
{
	if (isRunning())
		return;
	m_lastResult= eDeviceAccessResult::None;
	m_lastExitCode= -1;

	const std::string ruleFilePath= getRuleFilePath();
	std::error_code error;
	if (!std::filesystem::is_regular_file(ruleFilePath, error))
	{
		MIKAN_LOG_WARNING("DeviceAccessInstaller") << "The udev rule file is missing: " << ruleFilePath;
		finish(eDeviceAccessResult::RuleFileMissing, -1);
		return;
	}

	const std::vector<std::string> arguments= buildPkexecArguments(ruleFilePath);
	std::vector<char*> argv;
	for (const std::string& argument : arguments)
		argv.push_back(const_cast<char*>(argument.c_str()));
	argv.push_back(nullptr);

	pid_t pid= -1;
	const int spawnError= ::posix_spawnp(&pid, argv[0], nullptr, nullptr, argv.data(), environ);
	if (spawnError != 0)
	{
		MIKAN_LOG_WARNING("DeviceAccessInstaller") << "Could not start pkexec (errno " << spawnError << ")";
		finish(spawnError == ENOENT ? eDeviceAccessResult::PkexecMissing : eDeviceAccessResult::Failed, -1);
		return;
	}

	m_pid= (int)pid;
	MIKAN_LOG_INFO("DeviceAccessInstaller") << "Installing " << ruleFilePath << " to " << k_installedRulePath
											<< " through pkexec (pid " << m_pid << ")";
}

bool DeviceAccessInstaller::poll()
{
	if (m_pid <= 0)
		return false;

	int status= 0;
	const pid_t reaped= ::waitpid((pid_t)m_pid, &status, WNOHANG);
	if (reaped == 0)
		return false;

	m_pid= -1;
	if (reaped < 0)
	{
		finish(eDeviceAccessResult::Failed, -1);
		return true;
	}
	const bool bExited= WIFEXITED(status);
	const int exitCode= bExited ? WEXITSTATUS(status) : -1;
	finish(resultFromExit(bExited, exitCode), exitCode);
	return true;
}

#else

bool DeviceAccessInstaller::isSupported()
{
	return false;
}

DeviceAccessInstaller::~DeviceAccessInstaller()= default;

void DeviceAccessInstaller::start() {}

bool DeviceAccessInstaller::poll()
{
	return false;
}

#endif
