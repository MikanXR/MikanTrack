#include "TestCommon.h"

#include "DeviceAccessInstaller.h"

// The device access installer's pure parts: what each pkexec exit means, the
// argument list pkexec runs with, and the manual commands. Never starts the
// installer, which would ask for a password.

static int runDeviceAccessTest(const TestArgs&)
{
	const char* tag= "test-deviceaccess";
	int failures= 0;
	auto check= [&](bool bCondition, const std::string& name) {
		if (bCondition)
		{
			MIKAN_LOG_INFO(tag) << "PASS " << name;
		}
		else
		{
			MIKAN_LOG_ERROR(tag) << "FAIL " << name;
			failures++;
		}
	};

	// (a) Exit status to result
	{
		struct Case
		{
			bool bExited;
			int exitCode;
			eDeviceAccessResult expected;
		};
		const Case cases[]= {
			{true, 0, eDeviceAccessResult::Succeeded},
			{true, 126, eDeviceAccessResult::Dismissed},
			{true, 127, eDeviceAccessResult::NotAuthorized},
			{true, 1, eDeviceAccessResult::Failed},
			{true, 3, eDeviceAccessResult::Failed},
			{true, 5, eDeviceAccessResult::Failed},
			{false, -1, eDeviceAccessResult::Failed},
		};
		for (const Case& testCase : cases)
		{
			const eDeviceAccessResult result= DeviceAccessInstaller::resultFromExit(testCase.bExited, testCase.exitCode);
			check(result == testCase.expected,
				  std::string("(a) ") + (testCase.bExited ? "exit " + std::to_string(testCase.exitCode) : "signal") +
					  " -> " + DeviceAccessInstaller::toString(result));
		}
	}

	// A path with a space, a quote and shell syntax in it, which must reach
	// the install as one argument and the terminal as one word
	const std::string rulePath= "/home/user/My Mikan's $(rm -rf ~)/resources/linux/70-mikantrack-joycon.rules";

	// (b) pkexec's arguments carry the path as their own last element, and the
	// script never contains it
	{
		const std::vector<std::string> arguments= DeviceAccessInstaller::buildPkexecArguments(rulePath);
		for (size_t index= 0; index < arguments.size(); ++index)
			MIKAN_LOG_INFO(tag) << "(b) argv[" << index << "]: " << arguments[index];

		bool bPathOnlyLast= !arguments.empty() && arguments.back() == rulePath;
		for (size_t index= 0; index + 1 < arguments.size(); ++index)
			bPathOnlyLast&= arguments[index].find("My Mikan") == std::string::npos;
		check(bPathOnlyLast, "(b) the rule path is the last argument, whole, and in no other argument");
		check(arguments.size() == 7 && arguments[0] == "pkexec" && arguments[2] == "/bin/sh" && arguments[3] == "-c" &&
				  arguments[5] == "sh",
			  "(b) pkexec runs /bin/sh -c <script> sh <path>");
		const std::string& script= arguments.size() > 4 ? arguments[4] : std::string();
		check(script.find("\"$1\"") != std::string::npos &&
				  script.find(DeviceAccessInstaller::k_installedRulePath) != std::string::npos &&
				  script.find("udevadm control --reload") != std::string::npos &&
				  script.find("udevadm trigger --settle --subsystem-match=hidraw") != std::string::npos,
			  "(b) the script copies \"$1\" to the installed path, reloads the rules and triggers hidraw");
	}

	// (c) The manual commands, the same steps for a terminal
	{
		const std::string commands= DeviceAccessInstaller::buildManualCommands(rulePath);
		MIKAN_LOG_INFO(tag) << "(c) manual commands:\n" << commands;
		const std::string expected=
			"sudo install -m 0644 '/home/user/My Mikan'\\''s $(rm -rf ~)/resources/linux/70-mikantrack-joycon.rules' "
			"/etc/udev/rules.d/70-mikantrack-joycon.rules\n"
			"sudo udevadm control --reload\n"
			"sudo udevadm trigger --settle --subsystem-match=hidraw\n";
		check(commands == expected, "(c) the manual commands quote the path as one word and match the script's steps");
	}

	// (d) The shipped rule file, found from the binary's folder
	{
		const std::string ruleFilePath= DeviceAccessInstaller::getRuleFilePath();
		MIKAN_LOG_INFO(tag) << "(d) rule file: " << ruleFilePath;
		const std::filesystem::path path(ruleFilePath);
		check(path.is_absolute() && path.filename() == "70-mikantrack-joycon.rules" &&
				  path.parent_path().filename() == "linux" && std::filesystem::is_regular_file(path),
			  "(d) the rule file path is absolute and the file is there");
	}

	// (e) Only Linux can install, and elsewhere starting does nothing
	{
#if defined(__linux__)
		check(DeviceAccessInstaller::isSupported(), "(e) supported on Linux");
#else
		DeviceAccessInstaller installer;
		installer.start();
		check(!DeviceAccessInstaller::isSupported() && !installer.isRunning() && !installer.poll() &&
				  installer.getLastResult() == eDeviceAccessResult::None,
			  "(e) not supported here, and start leaves it idle");
#endif
	}

	MIKAN_LOG_INFO(tag) << (failures == 0 ? "ALL PASSED" : "FAILED") << " (" << failures << " failures)";
	return failures == 0 ? 0 : 1;
}

MIKAN_REGISTER_TEST("--test-deviceaccess",
					"Device access installer: pkexec exit mapping, argument list, manual commands",
					eTestCategory::SelfTest, runDeviceAccessTest)
