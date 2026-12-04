#include "JoyconDevice.h"

#include <cerrno>
#include <cstring>

#include <fcntl.h>
#include <poll.h>
#include <unistd.h>

#include "Logger.h"

// The report sizes the Joy-Con's HID report descriptor declares, each with its
// leading report id byte: output reports carry 48 bytes, input reports up to 361
static constexpr unsigned long k_inputReportLength= 362;
static constexpr unsigned long k_outputReportLength= 49;

bool JoyconDevice::openTransport()
{
	const int fd= ::open(m_devicePath.c_str(), O_RDWR | O_CLOEXEC);
	if (fd < 0)
	{
		const int openError= errno;
		if (openError == EACCES || openError == EPERM)
		{
			MIKAN_LOG_ERROR("JoyconDevice::open")
				<< m_friendlyName << ": access to " << m_devicePath
				<< " was refused - is the udev rule for Joy-Cons installed?";
		}
		else
		{
			MIKAN_LOG_ERROR("JoyconDevice::open")
				<< m_friendlyName << ": opening " << m_devicePath << " failed (" << std::strerror(openError) << ")";
		}
		return false;
	}

	m_fd= fd;
	m_inputReportLength= k_inputReportLength;
	m_outputReportLength= k_outputReportLength;
	return true;
}

// A controller that disconnects loses its node, and one that reconnects gets a
// node under a new name, so a missing node never comes back
bool JoyconDevice::isRemoved() const
{
	return ::access(m_devicePath.c_str(), F_OK) != 0 && errno == ENOENT;
}

void JoyconDevice::cancelTransportRead()
{
	// A read waits at most one poll timeout, after which the read thread sees
	// the stop request on its own
}

void JoyconDevice::closeTransport()
{
	if (m_fd >= 0)
	{
		::close(m_fd);
		m_fd= -1;
	}
}

bool JoyconDevice::writeReport(const std::vector<unsigned char>& report)
{
	if (m_fd < 0)
		return false;

	return ::write(m_fd, report.data(), report.size()) == (ssize_t)report.size();
}

int JoyconDevice::readReport(unsigned char* buffer, size_t bufferSize, int timeoutMs)
{
	pollfd pollEntry= {};
	pollEntry.fd= m_fd;
	pollEntry.events= POLLIN;

	const int pollResult= ::poll(&pollEntry, 1, timeoutMs);
	if (pollResult == 0)
		return 0;
	if (pollResult < 0)
		return errno == EINTR ? 0 : -1;

	// The node reports a hangup or an error once the controller disconnects
	if ((pollEntry.revents & (POLLERR | POLLHUP | POLLNVAL)) != 0)
		return -1;

	const ssize_t bytesRead= ::read(m_fd, buffer, bufferSize);
	if (bytesRead < 0)
		return (errno == EINTR || errno == EAGAIN) ? 0 : -1;

	return (int)bytesRead;
}
