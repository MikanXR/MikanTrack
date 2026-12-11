#include "JoyconDeviceManager.h"

#include "Logger.h"

// macOS has no Joy-Con enumeration yet, so a paired controller is never listed
bool JoyconDeviceManager::enumerateDevices(std::vector<FoundDevice>& outFound)
{
	// Said once, since every refresh enumerates
	static bool s_bLoggedUnsupported= false;
	if (!s_bLoggedUnsupported)
	{
		s_bLoggedUnsupported= true;
		MIKAN_LOG_INFO("JoyconDeviceManager") << "Joy-Con IMUs are not supported on macOS yet";
	}

	return true;
}
