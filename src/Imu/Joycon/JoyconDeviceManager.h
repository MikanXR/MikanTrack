#pragma once

#include <map>
#include <memory>
#include <string>
#include <vector>

#include "IImuDevice.h"
#include "JoyconDevice.h"

// Enumerates paired Joy-Cons. A Joy-Con appears here once the system has it
// paired as a Bluetooth HID device - pairing itself is done in the system's
// Bluetooth settings (hold the small sync button on the rail until the lights
// run).
//
// The enumeration is per platform: JoyconDeviceManagerWin32.cpp walks the
// Windows HID interface class, JoyconDeviceManagerLinux.cpp walks the hidraw
// nodes in sysfs. On Linux a node the user may not open is left out and
// remembered as refused, with one warning per node. JoyconDeviceManagerMac.cpp
// lists the HID devices IOKit matches to Nintendo's vendor id.
class JoyconDeviceManager : public IImuDeviceManager
{
public:
	JoyconDeviceManager()= default;
#if defined(__linux__)
	// Enumerates the hidraw class folder and device folder given in place of
	// /sys/class/hidraw and /dev, so a test can point discovery at a tree it built
	JoyconDeviceManager(const std::string& hidrawClassDir, const std::string& deviceDir);

	// The supported controllers found at the last refresh whose node the user
	// is refused access to, in device path order
	virtual std::vector<ImuRefusedDevice> getRefusedDevices() const override;
#endif
	virtual ~JoyconDeviceManager();

	virtual bool startup() override;
	virtual void shutdown() override;
	virtual void refreshConnectedDevices() override;
	virtual size_t getDeviceCount() const override { return m_devices.size(); }
	virtual std::shared_ptr<IImuDevice> getDeviceByIndex(size_t index) override
	{
		return index < m_devices.size() ? m_devices[index] : nullptr;
	}

private:
	struct FoundDevice
	{
		std::string devicePath;
		unsigned short productId= 0;
		// A driver of the system's own runs the controller: see JoyconDevice
		bool bHostManaged= false;
	};

	// Lists the connected supported controllers; false when the platform's
	// enumeration itself failed, which leaves the known devices as they are
	bool enumerateDevices(std::vector<FoundDevice>& outFound);

	std::vector<std::shared_ptr<JoyconDevice>> m_devices;

#if defined(__linux__)
	std::string m_hidrawClassDir= "/sys/class/hidraw";
	std::string m_deviceDir= "/dev";
	// Device path to the name the node's HID device publishes
	std::map<std::string, std::string> m_refusedDevices;
#endif
};
