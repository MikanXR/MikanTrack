#pragma once

struct SDL_Window;

// Gives a window the app icon. On Windows the exe's icon resource already
// does, so this does nothing there. Elsewhere it decodes the icon compiled
// into the executable and hands it to SDL. A window keeps the platform's
// default icon when the image does not decode.
void applyAppWindowIcon(SDL_Window* sdlWindow);
