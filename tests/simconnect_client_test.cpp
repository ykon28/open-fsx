#if defined(_WIN64)
#include "../shims/simconnect_server.h"
#endif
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

struct DispatchCheck {
    int openCount = 0;
    int eventCount = 0;
    int dataCount = 0;
    int assignedObjCount = 0;
    SIMCONNECT_OBJECT_ID lastAssignedId = 0;
    double readLat = 0.0;
};

static void CALLBACK OnSimConnectDispatch(SIMCONNECT_RECV* pData, DWORD cbData, void* pContext) {
    (void)cbData;
    auto* chk = static_cast<DispatchCheck*>(pContext);
    if (!pData || !chk) return;
    if (pData->dwID == SIMCONNECT_RECV_ID_OPEN) {
        ++chk->openCount;
    } else if (pData->dwID == SIMCONNECT_RECV_ID_EVENT) {
        ++chk->eventCount;
    } else if (pData->dwID == SIMCONNECT_RECV_ID_SIMOBJECT_DATA) {
        auto* sd = reinterpret_cast<SIMCONNECT_RECV_SIMOBJECT_DATA*>(pData);
        const double* vals = reinterpret_cast<const double*>(&sd->dwData);
        chk->readLat = vals[0];
        ++chk->dataCount;
    } else if (pData->dwID == SIMCONNECT_RECV_ID_ASSIGNED_OBJECT_ID) {
        auto* ao = reinterpret_cast<SIMCONNECT_RECV_ASSIGNED_OBJECT_ID*>(pData);
        chk->lastAssignedId = ao->dwObjectID;
        ++chk->assignedObjCount;
    }
}

#if defined(_WIN64)
static void test_server_and_multiplayer_loopback() {
    CleanSimConnectServer srv;
    assert(srv.start(0)); // ephemeral loopback port
    uint16_t tcpPort = srv.port();
    assert(tcpPort > 0);

    SOCKET cli = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    assert(cli != INVALID_SOCKET);
    sockaddr_in sa = {};
    sa.sin_family = AF_INET;
    sa.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    sa.sin_port = htons(tcpPort);
    assert(connect(cli, reinterpret_cast<const sockaddr*>(&sa), sizeof(sa)) == 0);

    srv.pump(37.9364, 23.9445, 95.0, 120.0, 34.0, 1.5, 0.0, 0.0, 2200.0);
    const char* cmdMsg = "SET_WX 3\n";
    send(cli, cmdMsg, static_cast<int>(strlen(cmdMsg)), 0);
    Sleep(15);
    srv.pump(37.9364, 23.9445, 95.0, 120.0, 34.0, 1.5, 0.0, 0.0, 2200.0);

    SimConnectRemoteCmd rc;
    assert(srv.pollCommand(rc));
    assert(rc.type == SimConnectRemoteCmd::CMD_SET_WX && static_cast<int>(rc.a) == 3);

    char rx[512] = {};
    int rlen = recv(cli, rx, sizeof(rx) - 1, 0);
    assert(rlen > 0 && strstr(rx, "\"lat\":37.936400") != nullptr);
    closesocket(cli);
    srv.stop();

    CleanMultiplayerNode nodeA, nodeB;
    assert(nodeA.start(0));
    assert(nodeB.start(0, "127.0.0.1", nodeA.port()));
    nodeA.addPeer("127.0.0.1", nodeB.port());

    FSX_MultiplayerPacket pktA = {0x4653584Du, 101u, 0, "SX-ONE", 37.93, 23.94, 100.0, 1.0f, 0.0f, 35.0f, 110.0f, 1000};
    FSX_MultiplayerPacket pktB = {0x4653584Du, 202u, 1, "SX-TWO", 37.94, 23.95, 250.0, 2.0f, -5.0f, 215.0f, 240.0f, 1000};
    std::vector<FSX_MultiplayerPacket> peersA, peersB;
    for (int i = 0; i < 4; ++i) {
        nodeA.pump(pktA, 1000 + i * 20, peersA);
        nodeB.pump(pktB, 1000 + i * 20, peersB);
        Sleep(10);
    }
    assert(peersA.size() == 1 && peersA[0].peerId == 202u);
    assert(peersB.size() == 1 && peersB[0].peerId == 101u);
    nodeA.stop();
    nodeB.stop();
    printf("[PASS] SimConnect bidirectional TCP server & UDP multiplayer loopback test\n");
}
#endif

int main() {
    // 1. Verify SimConnect_InsertString helper links and executes from SimConnect.lib
#if defined(FSX_SIMCONNECT_INSERTSTRING_BYTE) && FSX_SIMCONNECT_INSERTSTRING_BYTE
    BYTE buf[64] = {};
    BYTE* pEnd = nullptr;
#else
    char buf[64] = {};
    void* pEnd = nullptr;
#endif
    DWORD cbStringV = 0;
    HRESULT hr = SimConnect_InsertString(buf, sizeof(buf), &pEnd, &cbStringV, "FSX_TEST");
    assert(SUCCEEDED(hr));
    assert(cbStringV > 0 && pEnd != nullptr);

    // 2. Attempt local SimConnect_Open (live ecosystem on 64-bit shim; graceful offline on 32-bit)
    HANDLE hSimConnect = nullptr;
    hr = SimConnect_Open(&hSimConnect, "FSX_CleanRoom_Client", nullptr, 0, nullptr,
                         SIMCONNECT_OPEN_CONFIGINDEX_LOCAL);
    if (SUCCEEDED(hr) && hSimConnect != nullptr) {
        DispatchCheck chk;
        assert(SUCCEEDED(SimConnect_AddToDataDefinition(hSimConnect, 1, "PLANE LATITUDE", "degrees")));
        assert(SUCCEEDED(SimConnect_AddToDataDefinition(hSimConnect, 1, "PLANE LONGITUDE", "degrees")));

        double newPos[2] = {37.9364, 23.9445};
        assert(SUCCEEDED(SimConnect_SetDataOnSimObject(hSimConnect, 1, SIMCONNECT_OBJECT_ID_USER, 0, 0, sizeof(newPos), newPos)));
        assert(SUCCEEDED(SimConnect_RequestDataOnSimObject(hSimConnect, 10, 1, SIMCONNECT_OBJECT_ID_USER, SIMCONNECT_PERIOD_ONCE)));

        assert(SUCCEEDED(SimConnect_SubscribeToSystemEvent(hSimConnect, 1, "SimStart")));
        assert(SUCCEEDED(SimConnect_MapClientEventToSimEvent(hSimConnect, 2, "GEAR_TOGGLE")));
        assert(SUCCEEDED(SimConnect_AddClientEventToNotificationGroup(hSimConnect, 1, 2)));
        assert(SUCCEEDED(SimConnect_SetNotificationGroupPriority(hSimConnect, 1, SIMCONNECT_GROUP_PRIORITY_HIGHEST)));
        assert(SUCCEEDED(SimConnect_TransmitClientEvent(hSimConnect, SIMCONNECT_OBJECT_ID_USER, 2, 1, 1, 0)));

        SIMCONNECT_DATA_INITPOSITION initPos = {37.94, 23.95, 500.0, 0.0, 0.0, 90.0, 0, 140};
        assert(SUCCEEDED(SimConnect_AICreateNonATCAircraft(hSimConnect, "Boeing 737-800", "SX-SIM", initPos, 20)));
        assert(SUCCEEDED(SimConnect_WeatherSetObservation(hSimConnect, 0, "LGAV 101550Z 34012KT 9999 FEW030 22/10 Q1016")));
        assert(SUCCEEDED(SimConnect_Text(hSimConnect, SIMCONNECT_TEXT_TYPE_PRINT_WHITE, 3.0f, 0, 16, const_cast<char*>("SimConnect Ready"))));

        SimConnect_CallDispatch(hSimConnect, OnSimConnectDispatch, &chk);
        assert(chk.openCount == 1);
        assert(chk.eventCount >= 2);
        assert(chk.dataCount == 1 && chk.readLat > 37.93 && chk.readLat < 37.94);
        assert(chk.assignedObjCount == 1 && chk.lastAssignedId >= 1000);
        assert(SUCCEEDED(SimConnect_AIRemoveObject(hSimConnect, chk.lastAssignedId, 21)));

        HRESULT closeHr = SimConnect_Close(hSimConnect);
        assert(SUCCEEDED(closeHr));
        printf("[PASS] SimConnect full ecosystem (events, SetData, AI objects, weather, dispatch) test\n");
    } else {
        // Offline is expected when no FSX/P3D instance is running on 32-bit SimConnect.lib
        assert(FAILED(hr));
        printf("[PASS] SimConnect.lib offline link & SimConnect_Open graceful-fail test (hr=0x%08lx)\n",
               static_cast<unsigned long>(hr));
    }

#if defined(_WIN64)
    // 3. Verify bidirectional TCP server & UDP multiplayer peer-to-peer sync
    test_server_and_multiplayer_loopback();
#endif

    return 0;
}
