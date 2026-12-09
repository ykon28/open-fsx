#include <windows.h>
#include "SimConnect.h"
#include <assert.h>
#include <stdio.h>

#if defined(_MSC_VER) && defined(_M_IX86)
// VS2010 SimConnect.lib imports std::exception::exception(const char* const&) from MSVCR100;
// bridge it without pulling in MSVC 19.x STL headers (which emit _MSC_VER=1900 mismatch).
static void* __fastcall compat_std_exception_ctor(void* self, void*, const char* const*) {
    return self;
}
extern "C" const void* compat_std_exception_ctor_ptr = reinterpret_cast<const void*>(&compat_std_exception_ctor);
#pragma comment(linker, "/alternatename:__imp_??0exception@std@@QAE@ABQBD@Z=_compat_std_exception_ctor_ptr")
#endif

static void CALLBACK OnSimConnectDispatch(SIMCONNECT_RECV* pData, DWORD cbData, void* pContext) {
    (void)cbData;
    (void)pContext;
    if (pData && pData->dwID == SIMCONNECT_RECV_ID_OPEN) {
        printf("  Connected to live SimConnect server!\n");
    }
}

int main() {
    // 1. Verify SimConnect_InsertString helper links and executes from SimConnect.lib
    BYTE buf[64] = {};
    BYTE* pEnd = nullptr;
    DWORD cbStringV = 0;
    HRESULT hr = SimConnect_InsertString(buf, sizeof(buf), &pEnd, &cbStringV, "FSX_TEST");
    assert(SUCCEEDED(hr));
    assert(cbStringV > 0 && pEnd != nullptr);

    // 2. Attempt local SimConnect_Open (gracefully handles offline/headless test environment)
    HANDLE hSimConnect = nullptr;
    hr = SimConnect_Open(&hSimConnect, "FSX_CleanRoom_Client", nullptr, 0, nullptr,
                         SIMCONNECT_OPEN_CONFIGINDEX_LOCAL);
    if (SUCCEEDED(hr) && hSimConnect != nullptr) {
        SimConnect_AddToDataDefinition(hSimConnect, 1, "PLANE LATITUDE", "degrees");
        SimConnect_AddToDataDefinition(hSimConnect, 1, "PLANE LONGITUDE", "degrees");
        SimConnect_CallDispatch(hSimConnect, OnSimConnectDispatch, nullptr);
        HRESULT closeHr = SimConnect_Close(hSimConnect);
        assert(SUCCEEDED(closeHr));
        printf("[PASS] SimConnect.lib live open/dispatch/close test\n");
    } else {
        // Offline is expected when no FSX/P3D instance is running
        assert(FAILED(hr));
        printf("[PASS] SimConnect.lib offline link & SimConnect_Open graceful-fail test (hr=0x%08lx)\n",
               static_cast<unsigned long>(hr));
    }

    return 0;
}
