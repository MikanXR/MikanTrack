#include "IImuDevice.h"

#include "JoyconDeviceManager.h"

std::unique_ptr<IImuDeviceManager> createImuDeviceManager()
{
	return std::make_unique<JoyconDeviceManager>();
}
