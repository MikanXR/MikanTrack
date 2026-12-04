#include "TestCommon.h"

#include "JoyconDevice.h"
#include "JoyconDeviceManager.h"

#if defined(__linux__)
#include <filesystem>
#include <fstream>

#include <unistd.h>

// Enumeration over a hidraw tree built in a temp folder: one Joy-Con node the
// user may open and one with no permissions, which must be left out and
// remembered as refused, then found once access is granted
static int runRefusedNodeCheck()
{
	namespace fs= std::filesystem;

	if (::geteuid() == 0)
	{
		MIKAN_LOG_WARNING("test-joycon") << "(c) running as root, which no node refuses; SKIPPING";
		return 0;
	}

	const fs::path root= fs::temp_directory_path() / ("mikantrack-test-joycon-" + std::to_string(::getpid()));
	const fs::path classDir= root / "class";
	const fs::path deviceDir= root / "dev";
	std::error_code error;
	fs::remove_all(root, error);

	auto makeNode= [&](const std::string& nodeName, const std::string& hidId, const std::string& hidName,
					   fs::perms permissions) {
		fs::create_directories(classDir / nodeName / "device");
		std::ofstream(classDir / nodeName / "device" / "uevent")
			<< "DRIVER=nintendo\nHID_ID=" << hidId << "\nHID_NAME=" << hidName << "\n";
		fs::create_directories(deviceDir);
		std::ofstream(deviceDir / nodeName) << "";
		fs::permissions(deviceDir / nodeName, permissions);
	};
	makeNode("hidraw7", "0005:0000057E:00002006", "Joy-Con (L)", fs::perms::owner_read | fs::perms::owner_write);
	makeNode("hidraw8", "0005:0000057E:00002007", "Joy-Con (R)", fs::perms::none);
	// Another vendor's node, refused too, which must not be reported
	makeNode("hidraw9", "0003:0000187C:00000529", "Some Keyboard", fs::perms::none);

	const std::string openablePath= (deviceDir / "hidraw7").string();
	const std::string refusedPath= (deviceDir / "hidraw8").string();

	int result= 0;
	{
		JoyconDeviceManager manager(classDir.string(), deviceDir.string());
		// Two passes: the refused node is warned about in the first alone
		manager.refreshConnectedDevices();
		manager.refreshConnectedDevices();

		const std::vector<ImuRefusedDevice> refused= manager.getRefusedDevices();
		MIKAN_LOG_INFO("test-joycon")
			<< "(c) fake tree: " << manager.getDeviceCount() << " device(s), " << refused.size() << " refused"
			<< (refused.empty() ? std::string() : " (" + refused[0].displayName + " at " + refused[0].devicePath + ")");
		if (manager.getDeviceCount() != 1 ||
			std::string(manager.getDeviceByIndex(0)->getDevicePath()) != openablePath || refused.size() != 1 ||
			refused[0].devicePath != refusedPath || refused[0].displayName != "Joy-Con (R)")
		{
			MIKAN_LOG_ERROR("test-joycon") << "(c) FAILED: the refused node must be left out and remembered by name";
			result= 1;
		}

		// Granting access makes it a device and clears the refusal
		fs::permissions(deviceDir / "hidraw8", fs::perms::owner_read | fs::perms::owner_write);
		manager.refreshConnectedDevices();
		MIKAN_LOG_INFO("test-joycon")
			<< "(c) after granting access: " << manager.getDeviceCount() << " device(s), "
			<< manager.getRefusedDevices().size() << " refused";
		if (manager.getDeviceCount() != 2 || !manager.getRefusedDevices().empty())
		{
			MIKAN_LOG_ERROR("test-joycon") << "(c) FAILED: a node granted access must be found";
			result= 1;
		}
	}

	fs::remove_all(root, error);
	return result;
}
#endif

static int runJoyconTest(const TestArgs& args)
{
	int result= 0;

	// (a) Decode unit test: hand-built report bytes with known values
	{
		unsigned char report[64]= {};
		report[0]= 0x30;
		// sample 0 at offset 13: accel (1000, -2000, 4096), gyro (100, -100, 0)
		auto writeInt16= [&report](int offset, short value) {
			report[offset]= (unsigned char)(value & 0xFF);
			report[offset + 1]= (unsigned char)((value >> 8) & 0xFF);
		};
		writeInt16(13, 1000);
		writeInt16(15, -2000);
		writeInt16(17, 4096);
		writeInt16(19, 100);
		writeInt16(21, -100);
		writeInt16(23, 0);

		const ImuSample sample= JoyconDevice::decodeSample(report, 13, 1234.0);
		// 4096 raw * 0.000244 g * 9.80665 = ~9.80 m/s^2 (i.e. ~1g)
		const float expectedZ= 4096.f * 0.000244f * 9.80665f;
		const float expectedGyroX= 100.f * 0.070f * 0.01745329252f;
		MIKAN_LOG_INFO("test-joycon")
			<< "(a) decode: accel=(" << sample.acceleration.x << "," << sample.acceleration.y << ","
			<< sample.acceleration.z << ") gyro=(" << sample.angularVelocity.x << ","
			<< sample.angularVelocity.y << "," << sample.angularVelocity.z << ")";
		if (fabsf(sample.acceleration.z - expectedZ) > 1e-4f ||
			fabsf(sample.angularVelocity.x - expectedGyroX) > 1e-6f ||
			sample.acceleration.y >= 0.f || sample.angularVelocity.y >= 0.f ||
			sample.timestampMs != 1234.0)
		{
			MIKAN_LOG_ERROR("test-joycon") << "(a) FAILED: sample decode mismatch";
			result= 1;
		}
	}

	// (b) Live readout: enumerate, open, stream for a few seconds.
	// This is the hardware gate for the whole IMU feature - if a
	// Joy-Con won't stream here, nothing downstream can work.
	{
		JoyconDeviceManager manager;
		manager.startup();

		const size_t deviceCount= manager.getDeviceCount();
		MIKAN_LOG_INFO("test-joycon") << "(b) devices found: " << deviceCount;
		if (deviceCount == 0)
		{
			MIKAN_LOG_WARNING("test-joycon")
				<< "No Joy-Cons paired. Pair them in the system's Bluetooth settings first "
				   "(hold the small sync button on the rail until the lights run), then rerun.";
		}

		for (size_t deviceIndex= 0; deviceIndex < deviceCount; ++deviceIndex)
		{
			std::shared_ptr<IImuDevice> device= manager.getDeviceByIndex(deviceIndex);
			MIKAN_LOG_INFO("test-joycon")
				<< "  [" << deviceIndex << "] " << device->getFriendlyName() << " side="
				<< (device->getSide() == eImuSide::Left ? "Left"
													   : (device->getSide() == eImuSide::Right ? "Right"
																						      : "Unassigned"));
			if (!device->open())
			{
				MIKAN_LOG_ERROR("test-joycon") << "  open FAILED";
				result= 1;
			}
		}

		// Stream for 5 seconds, reporting once a second
		std::vector<ImuSample> samples;
		for (int second= 0; second < 5 && deviceCount > 0; ++second)
		{
			std::this_thread::sleep_for(std::chrono::seconds(1));
			for (size_t deviceIndex= 0; deviceIndex < deviceCount; ++deviceIndex)
			{
				std::shared_ptr<IImuDevice> device= manager.getDeviceByIndex(deviceIndex);
				samples.clear();
				device->fetchSamples(samples);
				if (samples.empty())
				{
					MIKAN_LOG_WARNING("test-joycon")
						<< "  " << device->getFriendlyName() << ": no samples this second";
					continue;
				}

				const ImuSample& newest= samples.back();
				const float accelMagnitude= glm::length(newest.acceleration);
				MIKAN_LOG_INFO("test-joycon")
					<< "  " << device->getFriendlyName() << ": " << samples.size() << " samples, "
					<< device->getSampleRateHz() << " Hz, battery "
					<< (int)(device->getBatteryLevel() * 100.f) << "%"
					<< " | accel (" << newest.acceleration.x << ", " << newest.acceleration.y << ", "
					<< newest.acceleration.z << ") |a|=" << accelMagnitude
					<< " | gyro (" << newest.angularVelocity.x << ", " << newest.angularVelocity.y
					<< ", " << newest.angularVelocity.z << ")";

				// Held still, |accel| must read ~9.81 - the single best
				// sanity check that scaling and decode are right
				if (second == 4 && fabsf(accelMagnitude - 9.80665f) > 2.5f)
				{
					MIKAN_LOG_WARNING("test-joycon")
						<< "  |accel| is " << accelMagnitude
						<< " m/s^2, expected ~9.81 when held still - check the accel scale";
				}
			}
		}

		bool bAnyStreamed= false;
		for (size_t deviceIndex= 0; deviceIndex < deviceCount; ++deviceIndex)
			bAnyStreamed|= manager.getDeviceByIndex(deviceIndex)->isStreaming();
		if (deviceCount > 0 && !bAnyStreamed)
		{
			MIKAN_LOG_ERROR("test-joycon")
				<< "(b) FAILED: devices opened but never streamed IMU samples";
			result= 1;
		}

		manager.shutdown();
	}

#if defined(__linux__)
	// (c) A controller whose node the user may not open
	if (runRefusedNodeCheck() != 0)
		result= 1;
#endif

	if (result == 0)
		MIKAN_LOG_INFO("test-joycon") << "Joy-Con checks passed";

	return result;
}

MIKAN_REGISTER_TEST("--test-joycon", "Joy-Con sample decode + live HID streaming", eTestCategory::Hardware, runJoyconTest);
