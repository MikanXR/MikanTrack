#include "JoyconDeviceManager.h"

#include <windows.h>

#include <setupapi.h>

extern "C"
{
#include <hidsdi.h>
}

#include "Logger.h"

bool JoyconDeviceManager::enumerateDevices(std::vector<FoundDevice>& outFound)
{
	GUID hidGuid;
	HidD_GetHidGuid(&hidGuid);

	HDEVINFO deviceInfoSet= SetupDiGetClassDevsA(&hidGuid, nullptr, nullptr,
												 DIGCF_PRESENT | DIGCF_DEVICEINTERFACE);
	if (deviceInfoSet == INVALID_HANDLE_VALUE)
	{
		MIKAN_LOG_ERROR("JoyconDeviceManager") << "SetupDiGetClassDevs failed";
		return false;
	}

	SP_DEVICE_INTERFACE_DATA interfaceData= {};
	interfaceData.cbSize= sizeof(interfaceData);
	for (DWORD index= 0; SetupDiEnumDeviceInterfaces(deviceInfoSet, nullptr, &hidGuid, index, &interfaceData);
		 ++index)
	{
		DWORD requiredSize= 0;
		SetupDiGetDeviceInterfaceDetailA(deviceInfoSet, &interfaceData, nullptr, 0, &requiredSize, nullptr);
		if (requiredSize == 0)
			continue;

		std::vector<unsigned char> detailBuffer(requiredSize, 0);
		auto* detail= reinterpret_cast<PSP_DEVICE_INTERFACE_DETAIL_DATA_A>(detailBuffer.data());
		detail->cbSize= sizeof(SP_DEVICE_INTERFACE_DETAIL_DATA_A);
		if (!SetupDiGetDeviceInterfaceDetailA(deviceInfoSet, &interfaceData, detail, requiredSize, nullptr,
											  nullptr))
		{
			continue;
		}

		// Probe VID/PID without disturbing a device we don't want: open
		// shared, query attributes, close.
		HANDLE probe= ::CreateFileA(detail->DevicePath, 0, FILE_SHARE_READ | FILE_SHARE_WRITE, nullptr,
									OPEN_EXISTING, 0, nullptr);
		if (probe == INVALID_HANDLE_VALUE)
			continue;

		HIDD_ATTRIBUTES attributes= {};
		attributes.Size= sizeof(attributes);
		const bool bHaveAttributes= HidD_GetAttributes(probe, &attributes) != FALSE;
		::CloseHandle(probe);

		if (!bHaveAttributes || attributes.VendorID != JoyconDevice::k_vendorId ||
			!JoyconDevice::isSupportedProductId(attributes.ProductID))
		{
			continue;
		}

		FoundDevice foundDevice;
		foundDevice.devicePath= detail->DevicePath;
		foundDevice.productId= attributes.ProductID;
		outFound.push_back(foundDevice);
	}

	SetupDiDestroyDeviceInfoList(deviceInfoSet);
	return true;
}
