#pragma once

#include <string>
#include <vector>

enum class eDeviceAccessResult : int
{
	// No install has finished since the last start (or ever)
	None= 0,
	Succeeded,
	// The user closed the password prompt (pkexec exit 126)
	Dismissed,
	// The system refused the authorization, or no authentication agent could
	// ask for it (pkexec exit 127)
	NotAuthorized,
	PkexecMissing,
	RuleFileMissing,
	// A step of the install failed, or pkexec ended without an exit code
	Failed,
};

// Grants this user access to the controllers' raw HID nodes for good by
// installing the udev rule the app ships under resources/linux. One privileged
// action under pkexec, so the user sees one password prompt: copy the rule to
// /etc/udev/rules.d with mode 0644, reload the rules, then replay the hidraw
// events so a controller already connected is granted at once.
//
// Never blocks the caller: start() spawns pkexec and returns, and poll(),
// called once per frame, reaps it once it exits. Linux only: elsewhere
// isSupported() is false and start() does nothing.
class DeviceAccessInstaller
{
public:
	static constexpr const char* k_installedRulePath= "/etc/udev/rules.d/70-mikantrack-joycon.rules";

	~DeviceAccessInstaller();

	static bool isSupported();

	// The rule file under the app's resource folder, as an absolute path
	static std::string getRuleFilePath();

	// The argument list pkexec runs with, pkexec itself first: a shell running
	// a fixed script that reads the rule file as its $1, with the path passed
	// as the list's last argument and never as part of the script
	static std::vector<std::string> buildPkexecArguments(const std::string& ruleFilePath);
	// The same three steps as commands for a terminal, one per line, for a
	// user to run by hand when the install cannot run here
	static std::string buildManualCommands(const std::string& ruleFilePath);
	// What a pkexec run that exited with exitCode means (bExited false: it was
	// ended by a signal and has no exit code)
	static eDeviceAccessResult resultFromExit(bool bExited, int exitCode);
	// The text id automation reports a result by
	static const char* toString(eDeviceAccessResult result);

	// Starts an install unless one is running. A missing rule file or a
	// missing pkexec finishes it at once with that result.
	void start();
	// Reaps a finished install; true on the call that saw it finish
	bool poll();
	bool isRunning() const { return m_pid > 0; }
	eDeviceAccessResult getLastResult() const { return m_lastResult; }
	// The exit code of the last finished install, -1 when it had none
	int getLastExitCode() const { return m_lastExitCode; }
	std::string getManualCommands() const { return buildManualCommands(getRuleFilePath()); }

private:
	void finish(eDeviceAccessResult result, int exitCode);

	// The running pkexec's process id, -1 when none runs
	int m_pid= -1;
	eDeviceAccessResult m_lastResult= eDeviceAccessResult::None;
	int m_lastExitCode= -1;
};
