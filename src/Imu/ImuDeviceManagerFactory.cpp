#include "IImuDevice.h"

#if defined(_WIN32)
#include "JoyconDeviceManager.h"

std::unique_ptr<IImuDeviceManager> createImuDeviceManager()
{
	return std::make_unique<JoyconDeviceManager>();
}
#else
namespace
{
// The manager of a platform with no IMU backend: discovery finds no device
class UnavailableImuDeviceManager : public IImuDeviceManager
{
public:
	virtual bool startup() override { return true; }
	virtual void shutdown() override {}
	virtual void refreshConnectedDevices() override {}
	virtual size_t getDeviceCount() const override { return 0; }
	virtual std::shared_ptr<IImuDevice> getDeviceByIndex(size_t) override { return nullptr; }
};
} // namespace

std::unique_ptr<IImuDeviceManager> createImuDeviceManager()
{
	return std::make_unique<UnavailableImuDeviceManager>();
}
#endif
