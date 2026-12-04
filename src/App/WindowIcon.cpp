#include "WindowIcon.h"

#if defined(_WIN32)
void applyAppWindowIcon(SDL_Window*) {}
#else
#include "SDL.h"

#include "opencv2/core.hpp"
#include "opencv2/imgcodecs.hpp"
#include "opencv2/imgproc.hpp"

#include "BrandingImages.h"
#include "Logger.h"

void applyAppWindowIcon(SDL_Window* sdlWindow)
{
	if (sdlWindow == nullptr)
		return;

	// The header only borrows the embedded bytes
	const cv::Mat encoded(1, (int)k_brandingIconPngSize, CV_8UC1, const_cast<unsigned char*>(k_brandingIconPng));
	cv::Mat image= cv::imdecode(encoded, cv::IMREAD_UNCHANGED);
	if (image.empty() || image.depth() != CV_8U)
	{
		MIKAN_LOG_WARNING("applyAppWindowIcon") << "Unable to decode the app icon";
		return;
	}

	// An icon without transparency decodes to three channels
	if (image.channels() == 3)
		cv::cvtColor(image, image, cv::COLOR_BGR2BGRA);
	else if (image.channels() == 1)
		cv::cvtColor(image, image, cv::COLOR_GRAY2BGRA);
	if (image.channels() != 4)
	{
		MIKAN_LOG_WARNING("applyAppWindowIcon") << "The app icon has " << image.channels() << " channels";
		return;
	}

	// The surface only borrows the decoded pixels, and SDL copies them
	SDL_Surface* iconSurface= SDL_CreateRGBSurfaceWithFormatFrom(image.data, image.cols, image.rows, 32,
																 (int)image.step, SDL_PIXELFORMAT_BGRA32);
	if (iconSurface == nullptr)
	{
		MIKAN_LOG_WARNING("applyAppWindowIcon") << "Unable to make the icon surface: " << SDL_GetError();
		return;
	}

	SDL_SetWindowIcon(sdlWindow, iconSurface);
	SDL_FreeSurface(iconSurface);
}
#endif
