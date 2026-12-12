#include "JoyconDevice.h"

#include <cstdlib>
#include <cstring>
#include <deque>

#include <CoreFoundation/CoreFoundation.h>
#include <IOKit/IOKitLib.h>
#include <IOKit/hid/IOHIDDevice.h>

#include "Logger.h"

// The transport over IOKit's HID device. A device path is "iohid:" and the registry
// entry id of the controller's HID service, which the device manager reads at enumeration.
//
// IOKit hands input reports to a callback on a run loop, where the protocol code asks for
// one report with a timeout. The device is scheduled on the read thread's run loop at that
// thread's first read, each read runs the loop until a report or the timeout, and the
// reports of one pass wait in a queue for the reads that follow.

namespace
{
// The report sizes the Joy-Con's HID report descriptor declares, each with its
// leading report id byte: output reports carry 48 bytes, input reports up to 361
constexpr unsigned long k_inputReportLength= 362;
constexpr unsigned long k_outputReportLength= 49;

const char* k_devicePathPrefix= "iohid:";

// Reports kept for the reads that follow. A read thread that falls this far behind loses
// the oldest ones.
constexpr size_t k_maxPendingReports= 32;

// The run loop mode the device is scheduled in, so a read runs no other source
const CFStringRef k_runLoopMode= CFSTR("MikanTrackJoyconRead");

struct MacTransport
{
	IOHIDDeviceRef device= nullptr;
	// The buffer IOKit writes each report into before the callback runs
	std::vector<unsigned char> callbackBuffer;
	// Read thread only: the callback runs inside that thread's run loop
	std::deque<std::vector<unsigned char>> pendingReports;
	// The read thread's run loop once the device is scheduled on it
	CFRunLoopRef runLoop= nullptr;
	std::atomic_bool bRemoved{false};
};

// The service for a device path, which the caller releases, or 0 when the path names none
io_service_t copyServiceForPath(const std::string& devicePath)
{
	const size_t prefixLength= std::strlen(k_devicePathPrefix);
	if (devicePath.compare(0, prefixLength, k_devicePathPrefix) != 0)
		return 0;

	const uint64_t entryId= std::strtoull(devicePath.c_str() + prefixLength, nullptr, 10);
	// The matching dictionary is consumed by the call
	return IOServiceGetMatchingService(kIOMainPortDefault, IORegistryEntryIDMatching(entryId));
}

void onInputReport(void* context, IOReturn result, void* sender, IOHIDReportType type, uint32_t reportId,
				   uint8_t* report, CFIndex reportLength)
{
	MacTransport* transport= (MacTransport*)context;
	if (result != kIOReturnSuccess || reportLength <= 0)
		return;

	if (transport->pendingReports.size() >= k_maxPendingReports)
		transport->pendingReports.pop_front();
	transport->pendingReports.emplace_back(report, report + reportLength);
}

void onDeviceRemoved(void* context, IOReturn result, void* sender)
{
	((MacTransport*)context)->bRemoved= true;
}
} // namespace

bool JoyconDevice::openTransport()
{
	const io_service_t service= copyServiceForPath(m_devicePath);
	if (service == 0)
	{
		MIKAN_LOG_ERROR("JoyconDevice::open") << m_friendlyName << ": " << m_devicePath << " is no longer connected";
		return false;
	}

	IOHIDDeviceRef device= IOHIDDeviceCreate(kCFAllocatorDefault, service);
	IOObjectRelease(service);
	if (device == nullptr)
	{
		MIKAN_LOG_ERROR("JoyconDevice::open") << m_friendlyName << ": no HID device for " << m_devicePath;
		return false;
	}

	const IOReturn openResult= IOHIDDeviceOpen(device, kIOHIDOptionsTypeNone);
	if (openResult != kIOReturnSuccess)
	{
		if (openResult == kIOReturnNotPermitted)
		{
			MIKAN_LOG_ERROR("JoyconDevice::open")
				<< m_friendlyName << ": macOS refused access to " << m_devicePath
				<< " - is MikanTrack allowed under Input Monitoring in the system's privacy settings?";
		}
		else
		{
			MIKAN_LOG_ERROR("JoyconDevice::open")
				<< m_friendlyName << ": opening " << m_devicePath << " failed (IOReturn 0x" << std::hex
				<< (unsigned int)openResult << ")";
		}
		CFRelease(device);
		return false;
	}

	MacTransport* transport= new MacTransport();
	transport->device= device;
	transport->callbackBuffer.resize(k_inputReportLength);
	IOHIDDeviceRegisterInputReportCallback(device, transport->callbackBuffer.data(),
										   (CFIndex)transport->callbackBuffer.size(), &onInputReport, transport);
	IOHIDDeviceRegisterRemovalCallback(device, &onDeviceRemoved, transport);

	m_macTransport= transport;
	m_inputReportLength= k_inputReportLength;
	m_outputReportLength= k_outputReportLength;
	return true;
}

// A controller that disconnects loses its service, and one that reconnects gets a service
// with a new entry id, so a missing service never comes back
bool JoyconDevice::isRemoved() const
{
	const io_service_t service= copyServiceForPath(m_devicePath);
	if (service == 0)
		return true;

	IOObjectRelease(service);
	return false;
}

void JoyconDevice::cancelTransportRead()
{
	// A read waits at most one timeout, after which the read thread sees the
	// stop request on its own and takes the device off its run loop
}

void JoyconDevice::closeTransport()
{
	MacTransport* transport= (MacTransport*)m_macTransport;
	if (transport == nullptr)
		return;

	// The read thread has ended, and took the device off its run loop as it did
	IOHIDDeviceRegisterInputReportCallback(transport->device, transport->callbackBuffer.data(),
										   (CFIndex)transport->callbackBuffer.size(), nullptr, nullptr);
	IOHIDDeviceRegisterRemovalCallback(transport->device, nullptr, nullptr);
	IOHIDDeviceClose(transport->device, kIOHIDOptionsTypeNone);
	CFRelease(transport->device);
	delete transport;
	m_macTransport= nullptr;
}

bool JoyconDevice::writeReport(const std::vector<unsigned char>& report)
{
	MacTransport* transport= (MacTransport*)m_macTransport;
	if (transport == nullptr || report.empty() || transport->bRemoved)
		return false;

	// The report id is the first byte and is sent with the rest
	return IOHIDDeviceSetReport(transport->device, kIOHIDReportTypeOutput, (CFIndex)report[0], report.data(),
								(CFIndex)report.size()) == kIOReturnSuccess;
}

int JoyconDevice::readReport(unsigned char* buffer, size_t bufferSize, int timeoutMs)
{
	MacTransport* transport= (MacTransport*)m_macTransport;
	if (transport == nullptr)
		return -1;

	if (transport->runLoop == nullptr)
	{
		transport->runLoop= CFRunLoopGetCurrent();
		IOHIDDeviceScheduleWithRunLoop(transport->device, transport->runLoop, k_runLoopMode);
	}

	if (transport->pendingReports.empty() && !transport->bRemoved)
		CFRunLoopRunInMode(k_runLoopMode, (CFTimeInterval)timeoutMs / 1000.0, true);

	int bytesRead= 0;
	if (!transport->pendingReports.empty())
	{
		const std::vector<unsigned char>& report= transport->pendingReports.front();
		bytesRead= (int)(report.size() < bufferSize ? report.size() : bufferSize);
		std::memcpy(buffer, report.data(), (size_t)bytesRead);
		transport->pendingReports.pop_front();
	}
	else if (transport->bRemoved)
	{
		bytesRead= -1;
	}

	// The device leaves the run loop on the thread that owns the loop, at the read
	// thread's last read
	if (bytesRead < 0 || m_bStopRequested)
	{
		IOHIDDeviceUnscheduleFromRunLoop(transport->device, transport->runLoop, k_runLoopMode);
		transport->runLoop= nullptr;
	}

	return bytesRead;
}
