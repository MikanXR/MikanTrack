#include "JoyconDevice.h"

#include "Logger.h"

// macOS has no Joy-Con transport yet. The device manager lists no controller
// there, so nothing opens a device, and each call reports failure if one does.

bool JoyconDevice::openTransport()
{
	MIKAN_LOG_ERROR("JoyconDevice::open") << m_friendlyName << ": Joy-Cons are not supported on macOS yet";
	return false;
}

bool JoyconDevice::isRemoved() const
{
	return true;
}

void JoyconDevice::cancelTransportRead()
{
}

void JoyconDevice::closeTransport()
{
}

bool JoyconDevice::writeReport(const std::vector<unsigned char>& report)
{
	return false;
}

int JoyconDevice::readReport(unsigned char* buffer, size_t bufferSize, int timeoutMs)
{
	return -1;
}
