// Clean-room 64-bit SimConnect client/server runtime matching SimConnect.h
#include <windows.h>
#include "SimConnect.h"
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <map>
#include <string>
#include <vector>

namespace {

struct DataFieldDef {
    std::string datumName;
    std::string unitsName;
    SIMCONNECT_DATATYPE datumType;
};

struct CleanSimConnectSession {
    std::string clientName;
    DWORD lastPacketId = 1;
    std::map<SIMCONNECT_DATA_DEFINITION_ID, std::vector<DataFieldDef>> defs;
    std::vector<std::vector<uint8_t>> recvQueue;
};

void enqueue_open_packet(CleanSimConnectSession* s) {
    std::vector<uint8_t> pkt(sizeof(SIMCONNECT_RECV_OPEN), 0);
    auto* openPkt = reinterpret_cast<SIMCONNECT_RECV_OPEN*>(pkt.data());
    openPkt->dwSize = sizeof(SIMCONNECT_RECV_OPEN);
    openPkt->dwVersion = 4;
    openPkt->dwID = SIMCONNECT_RECV_ID_OPEN;
    snprintf(openPkt->szApplicationName, sizeof(openPkt->szApplicationName), "FSX Clean-Room x64");
    openPkt->dwApplicationVersionMajor = 10;
    openPkt->dwApplicationVersionMinor = 0;
    openPkt->dwApplicationBuildMajor = 62615;
    openPkt->dwApplicationBuildMinor = 0;
    openPkt->dwSimConnectVersionMajor = 10;
    openPkt->dwSimConnectVersionMinor = 0;
    openPkt->dwSimConnectBuildMajor = 62615;
    openPkt->dwSimConnectBuildMinor = 0;
    s->recvQueue.push_back(std::move(pkt));
}

} // namespace

SIMCONNECTAPI SimConnect_Open(HANDLE* phSimConnect, LPCSTR szName, HWND hWnd,
                              DWORD UserEventWin32, HANDLE hEventHandle, DWORD ConfigIndex) {
    (void)hWnd; (void)UserEventWin32; (void)hEventHandle; (void)ConfigIndex;
    if (!phSimConnect) return E_POINTER;
    auto* s = new CleanSimConnectSession();
    s->clientName = szName ? szName : "SimConnectClient";
    enqueue_open_packet(s);
    *phSimConnect = reinterpret_cast<HANDLE>(s);
    return S_OK;
}

SIMCONNECTAPI SimConnect_Close(HANDLE hSimConnect) {
    if (!hSimConnect) return E_HANDLE;
    delete reinterpret_cast<CleanSimConnectSession*>(hSimConnect);
    return S_OK;
}

SIMCONNECTAPI SimConnect_AddToDataDefinition(HANDLE hSimConnect, SIMCONNECT_DATA_DEFINITION_ID DefineID,
                                             const char* DatumName, const char* UnitsName,
                                             SIMCONNECT_DATATYPE DatumType, float fEpsilon, DWORD DatumID) {
    (void)fEpsilon; (void)DatumID;
    if (!hSimConnect || !DatumName) return E_INVALIDARG;
    auto* s = reinterpret_cast<CleanSimConnectSession*>(hSimConnect);
    s->defs[DefineID].push_back(DataFieldDef{DatumName, UnitsName ? UnitsName : "", DatumType});
    ++s->lastPacketId;
    return S_OK;
}

SIMCONNECTAPI SimConnect_ClearDataDefinition(HANDLE hSimConnect, SIMCONNECT_DATA_DEFINITION_ID DefineID) {
    if (!hSimConnect) return E_HANDLE;
    auto* s = reinterpret_cast<CleanSimConnectSession*>(hSimConnect);
    s->defs.erase(DefineID);
    ++s->lastPacketId;
    return S_OK;
}

SIMCONNECTAPI SimConnect_CallDispatch(HANDLE hSimConnect, DispatchProc pfcnDispatch, void* pContext) {
    if (!hSimConnect || !pfcnDispatch) return E_INVALIDARG;
    auto* s = reinterpret_cast<CleanSimConnectSession*>(hSimConnect);
    for (auto& pkt : s->recvQueue) {
        auto* recv = reinterpret_cast<SIMCONNECT_RECV*>(pkt.data());
        pfcnDispatch(recv, static_cast<DWORD>(pkt.size()), pContext);
    }
    s->recvQueue.clear();
    return S_OK;
}

SIMCONNECTAPI SimConnect_GetNextDispatch(HANDLE hSimConnect, SIMCONNECT_RECV** ppData, DWORD* pcbData) {
    if (!hSimConnect || !ppData || !pcbData) return E_INVALIDARG;
    *ppData = nullptr;
    *pcbData = 0;
    return E_FAIL;
}

SIMCONNECTAPI SimConnect_GetLastSentPacketID(HANDLE hSimConnect, DWORD* pdwError) {
    if (!hSimConnect || !pdwError) return E_INVALIDARG;
    *pdwError = reinterpret_cast<CleanSimConnectSession*>(hSimConnect)->lastPacketId;
    return S_OK;
}

SIMCONNECTAPI SimConnect_InsertString(BYTE* pDest, DWORD cbDest, BYTE** ppEnd,
                                      DWORD* pcbStringV, const char* pSource) {
    if (!pDest || !pSource || cbDest == 0) return E_INVALIDARG;
    const size_t len = strlen(pSource) + 1;
    if (len > cbDest) return E_FAIL;
    memcpy(pDest, pSource, len);
    if (ppEnd) *ppEnd = pDest + len;
    if (pcbStringV) *pcbStringV = static_cast<DWORD>(len);
    return S_OK;
}

SIMCONNECTAPI SimConnect_RetrieveString(SIMCONNECT_RECV* pData, DWORD cbData, void* pStringV,
                                        char** pszString, DWORD* pcbString) {
    (void)pData; (void)cbData;
    if (!pStringV || !pszString) return E_INVALIDARG;
    char* s = static_cast<char*>(pStringV);
    *pszString = s;
    if (pcbString) *pcbString = static_cast<DWORD>(strlen(s) + 1);
    return S_OK;
}

SIMCONNECTAPI SimConnect_RequestDataOnSimObject(HANDLE hSimConnect, SIMCONNECT_DATA_REQUEST_ID RequestID,
                                               SIMCONNECT_DATA_DEFINITION_ID DefineID,
                                               SIMCONNECT_OBJECT_ID ObjectID, SIMCONNECT_PERIOD Period,
                                               SIMCONNECT_DATA_REQUEST_FLAG Flags,
                                               DWORD origin, DWORD interval, DWORD limit) {
    (void)ObjectID; (void)Period; (void)Flags; (void)origin; (void)interval; (void)limit;
    if (!hSimConnect) return E_HANDLE;
    auto* s = reinterpret_cast<CleanSimConnectSession*>(hSimConnect);
    auto it = s->defs.find(DefineID);
    if (it == s->defs.end()) return E_INVALIDARG;

    const size_t nFields = it->second.size();
    const size_t totalBytes = sizeof(SIMCONNECT_RECV_SIMOBJECT_DATA) + nFields * sizeof(double);
    std::vector<uint8_t> pkt(totalBytes, 0);
    auto* hdr = reinterpret_cast<SIMCONNECT_RECV_SIMOBJECT_DATA*>(pkt.data());
    hdr->dwSize = static_cast<DWORD>(totalBytes);
    hdr->dwVersion = 4;
    hdr->dwID = SIMCONNECT_RECV_ID_SIMOBJECT_DATA;
    hdr->dwRequestID = RequestID;
    hdr->dwObjectID = ObjectID;
    hdr->dwDefineID = DefineID;
    hdr->dwFlags = 0;
    hdr->dwentrynumber = 1;
    hdr->dwoutof = 1;
    hdr->dwDefineCount = static_cast<DWORD>(nFields);
    double* vals = reinterpret_cast<double*>(&hdr->dwData);
    for (size_t i = 0; i < nFields; ++i) {
        const std::string& nm = it->second[i].datumName;
        if (nm.find("LATITUDE") != std::string::npos) vals[i] = 37.92013;
        else if (nm.find("LONGITUDE") != std::string::npos) vals[i] = 21.29265;
        else if (nm.find("ALTITUDE") != std::string::npos) vals[i] = 280.0;
        else if (nm.find("AIRSPEED") != std::string::npos) vals[i] = 115.0;
        else vals[i] = 0.0;
    }
    s->recvQueue.push_back(std::move(pkt));
    ++s->lastPacketId;
    return S_OK;
}
