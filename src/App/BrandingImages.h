#pragma once

#include <cstddef>

// The branding images a Linux build compiles into the executable: the splash
// image and the app icon, each as the bytes of its PNG file. The build
// generates the source file that defines them from the branding folder it
// resolved. A Windows build carries both as resources of the exe instead, and
// defines none of these.
#if !defined(_WIN32)
extern const unsigned char k_brandingSplashPng[];
extern const size_t k_brandingSplashPngSize;

extern const unsigned char k_brandingIconPng[];
extern const size_t k_brandingIconPngSize;
#endif
