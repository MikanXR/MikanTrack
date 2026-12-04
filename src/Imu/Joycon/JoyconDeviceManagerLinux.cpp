#include "JoyconDeviceManager.h"

#include <cerrno>
#include <cstdlib>
#include <filesystem>
#include <fstream>

#include <unistd.h>

#include "Logger.h"

namespace
{
// The identity a hidraw node's HID device publishes in its uevent file
struct HidrawIdentity
{
	unsigned long vendorId= 0;
	unsigned long productId= 0;
	std::string name;
	// The kernel driver bound to the HID device, empty for none
	std::string driver;
};

// The kernel's own Joy-Con driver, which sets the controller up and keeps it
// streaming for as long as it is connected
const char* k_kernelJoyconDriver= "nintendo";

// Reads HID_ID (bus:vendor:product, in hex), HID_NAME and DRIVER; false when the file
// is missing or holds no HID_ID
bool readHidrawIdentity(const std::filesystem::path& ueventPath, HidrawIdentity& outIdentity)
{
	std::ifstream uevent(ueventPath);
	if (!uevent)
		return false;

	bool bHaveId= false;
	std::string line;
	while (std::getline(uevent, line))
	{
		if (line.rfind("HID_ID=", 0) == 0)
		{
			const std::string value= line.substr(7);
			const size_t vendorStart= value.find(':');
			const size_t productStart= vendorStart == std::string::npos ? std::string::npos
																		 : value.find(':', vendorStart + 1);
			if (productStart == std::string::npos)
				return false;

			outIdentity.vendorId= std::strtoul(value.c_str() + vendorStart + 1, nullptr, 16);
			outIdentity.productId= std::strtoul(value.c_str() + productStart + 1, nullptr, 16);
			bHaveId= true;
		}
		else if (line.rfind("HID_NAME=", 0) == 0)
		{
			outIdentity.name= line.substr(9);
		}
		else if (line.rfind("DRIVER=", 0) == 0)
		{
			outIdentity.driver= line.substr(7);
		}
	}
	return bHaveId;
}
} // namespace

JoyconDeviceManager::JoyconDeviceManager(const std::string& hidrawClassDir, const std::string& deviceDir)
	: m_hidrawClassDir(hidrawClassDir)
	, m_deviceDir(deviceDir)
{
}

bool JoyconDeviceManager::enumerateDevices(std::vector<FoundDevice>& outFound)
{
	// No hidraw class folder (a machine with no HID device) lists nothing
	std::map<std::string, std::string> refusedDevices;
	std::error_code error;
	for (std::filesystem::directory_iterator entry(m_hidrawClassDir, error), end; !error && entry != end;
		 entry.increment(error))
	{
		const std::string nodeName= entry->path().filename().string();

		HidrawIdentity identity;
		if (!readHidrawIdentity(entry->path() / "device" / "uevent", identity) ||
			identity.vendorId != JoyconDevice::k_vendorId ||
			!JoyconDevice::isSupportedProductId((unsigned short)identity.productId))
		{
			continue;
		}

		const std::string devicePath= m_deviceDir + "/" + nodeName;
		if (::access(devicePath.c_str(), R_OK | W_OK) != 0)
		{
			// A controller that is present but closed to this user is reported,
			// once for as long as it stays refused, rather than passed over as
			// absent
			if (errno == EACCES || errno == EPERM)
			{
				refusedDevices[devicePath]= identity.name;
				if (m_refusedDevices.count(devicePath) == 0)
				{
					MIKAN_LOG_WARNING("JoyconDeviceManager")
						<< identity.name << " is connected at " << devicePath
						<< ", but access to it was refused. Grant access from the IMU stage's "
						   "inspector, or install the udev rule resources/linux/70-mikantrack-joycon.rules, "
						   "to let this user open it.";
				}
			}
			continue;
		}

		FoundDevice foundDevice;
		foundDevice.devicePath= devicePath;
		foundDevice.productId= (unsigned short)identity.productId;
		foundDevice.bHostManaged= identity.driver == k_kernelJoyconDriver;
		outFound.push_back(foundDevice);
	}

	m_refusedDevices= std::move(refusedDevices);
	return true;
}

std::vector<ImuRefusedDevice> JoyconDeviceManager::getRefusedDevices() const
{
	std::vector<ImuRefusedDevice> refused;
	for (const auto& [devicePath, displayName] : m_refusedDevices)
	{
		ImuRefusedDevice device;
		device.displayName= displayName;
		device.devicePath= devicePath;
		refused.push_back(device);
	}
	return refused;
}
