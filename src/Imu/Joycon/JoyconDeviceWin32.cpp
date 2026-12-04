#include "JoyconDevice.h"

#include <windows.h>

extern "C"
{
#include <hidsdi.h>
}

#include "Logger.h"

bool JoyconDevice::openTransport()
{
	HANDLE handle= ::CreateFileA(m_devicePath.c_str(), GENERIC_READ | GENERIC_WRITE,
								 FILE_SHARE_READ | FILE_SHARE_WRITE, nullptr, OPEN_EXISTING,
								 FILE_FLAG_OVERLAPPED, nullptr);
	if (handle == INVALID_HANDLE_VALUE)
	{
		MIKAN_LOG_ERROR("JoyconDevice::open")
			<< m_friendlyName << ": CreateFile failed (" << ::GetLastError()
			<< ") - is the controller paired and not claimed by another app?";
		return false;
	}

	// Report lengths come from the HID caps (Windows requires writes/reads of
	// exactly these sizes, zero padded)
	PHIDP_PREPARSED_DATA preparsed= nullptr;
	if (!HidD_GetPreparsedData(handle, &preparsed))
	{
		MIKAN_LOG_ERROR("JoyconDevice::open") << m_friendlyName << ": HidD_GetPreparsedData failed";
		::CloseHandle(handle);
		return false;
	}
	HIDP_CAPS caps= {};
	const bool bHaveCaps= HidP_GetCaps(preparsed, &caps) == HIDP_STATUS_SUCCESS;
	HidD_FreePreparsedData(preparsed);
	if (!bHaveCaps)
	{
		MIKAN_LOG_ERROR("JoyconDevice::open") << m_friendlyName << ": HidP_GetCaps failed";
		::CloseHandle(handle);
		return false;
	}

	HANDLE readEvent= ::CreateEvent(nullptr, TRUE, FALSE, nullptr);
	if (readEvent == nullptr)
	{
		MIKAN_LOG_ERROR("JoyconDevice::open") << m_friendlyName << ": CreateEvent failed";
		::CloseHandle(handle);
		return false;
	}

	m_handle= handle;
	m_readEvent= readEvent;
	m_inputReportLength= caps.InputReportByteLength;
	m_outputReportLength= caps.OutputReportByteLength;
	return true;
}

// A controller that reconnects comes back under the device path it had, so
// reopening it is always worth trying
bool JoyconDevice::isRemoved() const
{
	return false;
}

void JoyconDevice::cancelTransportRead()
{
	if (m_handle != nullptr)
		::CancelIoEx((HANDLE)m_handle, nullptr);
}

void JoyconDevice::closeTransport()
{
	if (m_handle != nullptr)
	{
		::CloseHandle((HANDLE)m_handle);
		m_handle= nullptr;
	}
	if (m_readEvent != nullptr)
	{
		::CloseHandle((HANDLE)m_readEvent);
		m_readEvent= nullptr;
	}
}

bool JoyconDevice::writeReport(const std::vector<unsigned char>& report)
{
	if (m_handle == nullptr)
		return false;

	// Overlapped write (the handle is opened FILE_FLAG_OVERLAPPED)
	OVERLAPPED overlapped= {};
	overlapped.hEvent= ::CreateEvent(nullptr, TRUE, FALSE, nullptr);
	if (overlapped.hEvent == nullptr)
		return false;

	DWORD written= 0;
	bool bSuccess= ::WriteFile((HANDLE)m_handle, report.data(), (DWORD)report.size(), &written, &overlapped) != FALSE;
	if (!bSuccess && ::GetLastError() == ERROR_IO_PENDING)
		bSuccess= ::WaitForSingleObject(overlapped.hEvent, 200) == WAIT_OBJECT_0 &&
			::GetOverlappedResult((HANDLE)m_handle, &overlapped, &written, FALSE) != FALSE;
	if (!bSuccess)
		::CancelIo((HANDLE)m_handle);

	::CloseHandle(overlapped.hEvent);
	return bSuccess;
}

int JoyconDevice::readReport(unsigned char* buffer, size_t bufferSize, int timeoutMs)
{
	OVERLAPPED overlapped= {};
	overlapped.hEvent= (HANDLE)m_readEvent;
	::ResetEvent((HANDLE)m_readEvent);

	DWORD bytesRead= 0;
	if (::ReadFile((HANDLE)m_handle, buffer, (DWORD)bufferSize, &bytesRead, &overlapped) != FALSE)
		return (int)bytesRead;

	if (::GetLastError() != ERROR_IO_PENDING)
		return -1;

	const DWORD waitResult= ::WaitForSingleObject((HANDLE)m_readEvent, (DWORD)timeoutMs);
	if (waitResult == WAIT_TIMEOUT)
	{
		::CancelIo((HANDLE)m_handle);
		return 0;
	}
	if (waitResult != WAIT_OBJECT_0 || !::GetOverlappedResult((HANDLE)m_handle, &overlapped, &bytesRead, FALSE))
		return -1;

	return (int)bytesRead;
}
