// Minimal 64-bit add-on probe proving the DLL.xml loader resolves and invokes
// DllStartName/DllStopName.
#include <windows.h>

namespace {
int g_starts = 0;
int g_stops = 0;
}

extern "C" __declspec(dllexport) void __cdecl DllStart(void) { ++g_starts; }
extern "C" __declspec(dllexport) void __cdecl DllStop(void)  { ++g_stops; }

extern "C" __declspec(dllexport) int __cdecl ProbeStarts(void) { return g_starts; }
extern "C" __declspec(dllexport) int __cdecl ProbeStops(void)  { return g_stops; }

BOOL APIENTRY DllMain(HMODULE, DWORD, LPVOID) { return TRUE; }
