#include "JoyconDeviceManager.h"

#include <CoreFoundation/CoreFoundation.h>
#include <IOKit/IOKitLib.h>
#include <IOKit/hid/IOHIDDevice.h>
#include <IOKit/hid/IOHIDKeys.h>
#include <IOKit/hid/IOHIDManager.h>

#include "Logger.h"

namespace
{
bool readIntProperty(IOHIDDeviceRef device, CFStringRef key, int& outValue)
{
	const CFTypeRef value= IOHIDDeviceGetProperty(device, key);
	return value != nullptr && CFGetTypeID(value) == CFNumberGetTypeID() &&
		CFNumberGetValue((CFNumberRef)value, kCFNumberIntType, &outValue);
}
} // namespace

// Lists Nintendo's HID devices through a HID manager made for the one call. A device's
// path is "iohid:" and the registry entry id of its service, which JoyconDevice opens.
bool JoyconDeviceManager::enumerateDevices(std::vector<FoundDevice>& outFound)
{
	IOHIDManagerRef manager= IOHIDManagerCreate(kCFAllocatorDefault, kIOHIDOptionsTypeNone);
	if (manager == nullptr)
	{
		MIKAN_LOG_WARNING("JoyconDeviceManager") << "The HID manager could not be created";
		return false;
	}

	const int vendorId= JoyconDevice::k_vendorId;
	CFNumberRef vendorNumber= CFNumberCreate(kCFAllocatorDefault, kCFNumberIntType, &vendorId);
	const void* matchKeys[]= {CFSTR(kIOHIDVendorIDKey)};
	const void* matchValues[]= {vendorNumber};
	CFDictionaryRef matching= CFDictionaryCreate(kCFAllocatorDefault, matchKeys, matchValues, 1,
												 &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);
	IOHIDManagerSetDeviceMatching(manager, matching);
	CFRelease(matching);
	CFRelease(vendorNumber);

	// No matching device gives no set at all
	CFSetRef deviceSet= IOHIDManagerCopyDevices(manager);
	if (deviceSet != nullptr)
	{
		const CFIndex deviceCount= CFSetGetCount(deviceSet);
		std::vector<const void*> devices((size_t)deviceCount);
		CFSetGetValues(deviceSet, devices.data());

		for (const void* entry : devices)
		{
			IOHIDDeviceRef device= (IOHIDDeviceRef)entry;

			int productId= 0;
			if (!readIntProperty(device, CFSTR(kIOHIDProductIDKey), productId) ||
				!JoyconDevice::isSupportedProductId((unsigned short)productId))
			{
				continue;
			}

			uint64_t entryId= 0;
			const io_service_t service= IOHIDDeviceGetService(device);
			if (service == 0 || IORegistryEntryGetRegistryEntryID(service, &entryId) != KERN_SUCCESS)
				continue;

			FoundDevice foundDevice;
			foundDevice.devicePath= "iohid:" + std::to_string(entryId);
			foundDevice.productId= (unsigned short)productId;
			outFound.push_back(foundDevice);
		}

		CFRelease(deviceSet);
	}

	CFRelease(manager);
	return true;
}
