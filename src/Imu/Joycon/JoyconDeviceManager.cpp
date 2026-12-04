#include "JoyconDeviceManager.h"

#include "Logger.h"

JoyconDeviceManager::~JoyconDeviceManager()
{
	shutdown();
}

bool JoyconDeviceManager::startup()
{
	refreshConnectedDevices();
	return true;
}

void JoyconDeviceManager::shutdown()
{
	for (std::shared_ptr<JoyconDevice>& device : m_devices)
		device->close();
	m_devices.clear();
}

void JoyconDeviceManager::refreshConnectedDevices()
{
	std::vector<FoundDevice> found;
	if (!enumerateDevices(found))
		return;

	std::vector<std::shared_ptr<JoyconDevice>> devices;
	for (const FoundDevice& foundDevice : found)
	{
		// Keep an already-open device object (and its stream) across refreshes
		bool bReused= false;
		for (std::shared_ptr<JoyconDevice>& existing : m_devices)
		{
			if (existing != nullptr && foundDevice.devicePath == existing->getDevicePath())
			{
				devices.push_back(std::move(existing));
				bReused= true;
				break;
			}
		}
		if (!bReused)
			devices.push_back(std::make_shared<JoyconDevice>(foundDevice.devicePath, foundDevice.productId,
															 foundDevice.bHostManaged));
	}

	// Anything not carried over is gone. Dropping the reference closes it
	// through the destructor unless a consumer still holds one - deliberately
	// NOT an explicit close here: this runs on the discovery worker, and
	// closing a device out from under the thread draining its samples is what
	// shared ownership exists to prevent. The last holder closes it.
	m_devices= std::move(devices);

	MIKAN_LOG_INFO("JoyconDeviceManager") << m_devices.size() << " Joy-Con device(s) found";
}
