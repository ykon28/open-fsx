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

struct AiObjectRecord {
    SIMCONNECT_OBJECT_ID objectId = 0;
    std::string title;
    std::string tailNumber;
    std::string airportIcao;
    SIMCONNECT_DATA_INITPOSITION initPos = {};
};

struct CleanSimConnectSession {
    std::string clientName;
    DWORD lastPacketId = 1;
    SIMCONNECT_OBJECT_ID nextObjectId = 1000;
    std::map<SIMCONNECT_DATA_DEFINITION_ID, std::vector<DataFieldDef>> defs;
    std::map<SIMCONNECT_OBJECT_ID, std::map<SIMCONNECT_DATA_DEFINITION_ID, std::vector<uint8_t>>> objectData;
    std::map<SIMCONNECT_CLIENT_EVENT_ID, std::string> clientEvents;
    std::map<SIMCONNECT_CLIENT_EVENT_ID, std::string> systemEvents;
    std::map<SIMCONNECT_NOTIFICATION_GROUP_ID, std::vector<SIMCONNECT_CLIENT_EVENT_ID>> notifGroups;
    std::map<SIMCONNECT_OBJECT_ID, AiObjectRecord> aiObjects;
    std::string lastMetar;
    std::string lastText;
    std::vector<std::vector<uint8_t>> recvQueue;
    std::vector<uint8_t> activeDispatchBuf;
};

void enqueue_event_packet(CleanSimConnectSession* s, SIMCONNECT_NOTIFICATION_GROUP_ID groupId,
                          SIMCONNECT_CLIENT_EVENT_ID eventId, DWORD dwData) {
    std::vector<uint8_t> pkt(sizeof(SIMCONNECT_RECV_EVENT), 0);
    auto* ev = reinterpret_cast<SIMCONNECT_RECV_EVENT*>(pkt.data());
    ev->dwSize = sizeof(SIMCONNECT_RECV_EVENT);
    ev->dwVersion = 4;
    ev->dwID = SIMCONNECT_RECV_ID_EVENT;
    ev->uGroupID = groupId;
    ev->uEventID = eventId;
    ev->dwData = dwData;
    s->recvQueue.push_back(std::move(pkt));
}

void enqueue_assigned_object_packet(CleanSimConnectSession* s, SIMCONNECT_DATA_REQUEST_ID reqId,
                                    SIMCONNECT_OBJECT_ID objId) {
    std::vector<uint8_t> pkt(sizeof(SIMCONNECT_RECV_ASSIGNED_OBJECT_ID), 0);
    auto* pk = reinterpret_cast<SIMCONNECT_RECV_ASSIGNED_OBJECT_ID*>(pkt.data());
    pk->dwSize = sizeof(SIMCONNECT_RECV_ASSIGNED_OBJECT_ID);
    pk->dwVersion = 4;
    pk->dwID = SIMCONNECT_RECV_ID_ASSIGNED_OBJECT_ID;
    pk->dwRequestID = reqId;
    pk->dwObjectID = objId;
    s->recvQueue.push_back(std::move(pkt));
}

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
    auto* s = reinterpret_cast<CleanSimConnectSession*>(hSimConnect);
    if (s->recvQueue.empty()) {
        *ppData = nullptr;
        *pcbData = 0;
        return E_FAIL;
    }
    s->activeDispatchBuf = std::move(s->recvQueue.front());
    s->recvQueue.erase(s->recvQueue.begin());
    *ppData = reinterpret_cast<SIMCONNECT_RECV*>(s->activeDispatchBuf.data());
    *pcbData = static_cast<DWORD>(s->activeDispatchBuf.size());
    return S_OK;
}

SIMCONNECTAPI SimConnect_GetLastSentPacketID(HANDLE hSimConnect, DWORD* pdwError) {
    if (!hSimConnect || !pdwError) return E_INVALIDARG;
    *pdwError = reinterpret_cast<CleanSimConnectSession*>(hSimConnect)->lastPacketId;
    return S_OK;
}

#if defined(FSX_SIMCONNECT_INSERTSTRING_BYTE) && FSX_SIMCONNECT_INSERTSTRING_BYTE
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
#else
SIMCONNECTAPI SimConnect_InsertString(char* pDest, DWORD cbDest, void** ppEnd,
                                      DWORD* pcbStringV, const char* pSource) {
    if (!pDest || !pSource || cbDest == 0) return E_INVALIDARG;
    const size_t len = strlen(pSource) + 1;
    if (len > cbDest) return E_FAIL;
    memcpy(pDest, pSource, len);
    if (ppEnd) *ppEnd = pDest + len;
    if (pcbStringV) *pcbStringV = static_cast<DWORD>(len);
    return S_OK;
}
#endif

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
    auto objIt = s->objectData.find(ObjectID);
    bool copied = false;
    if (objIt != s->objectData.end()) {
        auto defIt = objIt->second.find(DefineID);
        if (defIt != objIt->second.end() && defIt->second.size() >= nFields * sizeof(double)) {
            memcpy(vals, defIt->second.data(), nFields * sizeof(double));
            copied = true;
        }
    }
    if (!copied) {
        for (size_t i = 0; i < nFields; ++i) {
            const std::string& nm = it->second[i].datumName;
            if (nm.find("LATITUDE") != std::string::npos) vals[i] = 37.92013;
            else if (nm.find("LONGITUDE") != std::string::npos) vals[i] = 21.29265;
            else if (nm.find("ALTITUDE") != std::string::npos) vals[i] = 280.0;
            else if (nm.find("AIRSPEED") != std::string::npos) vals[i] = 115.0;
            else vals[i] = 0.0;
        }
    }
    s->recvQueue.push_back(std::move(pkt));
    ++s->lastPacketId;
    return S_OK;
}

SIMCONNECTAPI SimConnect_SetDataOnSimObject(HANDLE hSimConnect, SIMCONNECT_DATA_DEFINITION_ID DefineID,
                                           SIMCONNECT_OBJECT_ID ObjectID, SIMCONNECT_DATA_SET_FLAG Flags,
                                           DWORD ArrayCount, DWORD cbUnitSize, void* pDataSet) {
    (void)Flags;
    if (!hSimConnect || !pDataSet || cbUnitSize == 0) return E_INVALIDARG;
    auto* s = reinterpret_cast<CleanSimConnectSession*>(hSimConnect);
    const size_t nBytes = static_cast<size_t>(ArrayCount > 0 ? ArrayCount : 1) * cbUnitSize;
    std::vector<uint8_t>& dst = s->objectData[ObjectID][DefineID];
    dst.resize(nBytes);
    memcpy(dst.data(), pDataSet, nBytes);
    ++s->lastPacketId;
    return S_OK;
}

SIMCONNECTAPI SimConnect_SubscribeToSystemEvent(HANDLE hSimConnect, SIMCONNECT_CLIENT_EVENT_ID EventID,
                                                const char* SystemEventName) {
    if (!hSimConnect || !SystemEventName) return E_INVALIDARG;
    auto* s = reinterpret_cast<CleanSimConnectSession*>(hSimConnect);
    s->systemEvents[EventID] = SystemEventName;
    if (_stricmp(SystemEventName, "SimStart") == 0 || _stricmp(SystemEventName, "1sec") == 0 ||
        _stricmp(SystemEventName, "FlightLoaded") == 0) {
        enqueue_event_packet(s, SIMCONNECT_GROUP_PRIORITY_HIGHEST, EventID, 1);
    }
    ++s->lastPacketId;
    return S_OK;
}

SIMCONNECTAPI SimConnect_UnsubscribeFromSystemEvent(HANDLE hSimConnect, SIMCONNECT_CLIENT_EVENT_ID EventID) {
    if (!hSimConnect) return E_HANDLE;
    auto* s = reinterpret_cast<CleanSimConnectSession*>(hSimConnect);
    s->systemEvents.erase(EventID);
    ++s->lastPacketId;
    return S_OK;
}

SIMCONNECTAPI SimConnect_MapClientEventToSimEvent(HANDLE hSimConnect, SIMCONNECT_CLIENT_EVENT_ID EventID,
                                                  const char* EventName) {
    if (!hSimConnect) return E_HANDLE;
    auto* s = reinterpret_cast<CleanSimConnectSession*>(hSimConnect);
    s->clientEvents[EventID] = EventName ? EventName : "";
    ++s->lastPacketId;
    return S_OK;
}

SIMCONNECTAPI SimConnect_AddClientEventToNotificationGroup(HANDLE hSimConnect, SIMCONNECT_NOTIFICATION_GROUP_ID GroupID,
                                                           SIMCONNECT_CLIENT_EVENT_ID EventID, BOOL bMaskable) {
    (void)bMaskable;
    if (!hSimConnect) return E_HANDLE;
    auto* s = reinterpret_cast<CleanSimConnectSession*>(hSimConnect);
    s->notifGroups[GroupID].push_back(EventID);
    ++s->lastPacketId;
    return S_OK;
}

SIMCONNECTAPI SimConnect_SetNotificationGroupPriority(HANDLE hSimConnect, SIMCONNECT_NOTIFICATION_GROUP_ID GroupID,
                                                      DWORD uPriority) {
    (void)GroupID; (void)uPriority;
    if (!hSimConnect) return E_HANDLE;
    ++reinterpret_cast<CleanSimConnectSession*>(hSimConnect)->lastPacketId;
    return S_OK;
}

SIMCONNECTAPI SimConnect_TransmitClientEvent(HANDLE hSimConnect, SIMCONNECT_OBJECT_ID ObjectID,
                                             SIMCONNECT_CLIENT_EVENT_ID EventID, DWORD dwData,
                                             SIMCONNECT_NOTIFICATION_GROUP_ID GroupID, SIMCONNECT_EVENT_FLAG Flags) {
    (void)ObjectID; (void)Flags;
    if (!hSimConnect) return E_HANDLE;
    auto* s = reinterpret_cast<CleanSimConnectSession*>(hSimConnect);
    enqueue_event_packet(s, GroupID, EventID, dwData);
    ++s->lastPacketId;
    return S_OK;
}

SIMCONNECTAPI SimConnect_AICreateParkedATCAircraft(HANDLE hSimConnect, const char* szContainerTitle,
                                                   const char* szTailNumber, const char* szAirportID,
                                                   SIMCONNECT_DATA_REQUEST_ID RequestID) {
    if (!hSimConnect || !szContainerTitle) return E_INVALIDARG;
    auto* s = reinterpret_cast<CleanSimConnectSession*>(hSimConnect);
    SIMCONNECT_OBJECT_ID oid = s->nextObjectId++;
    AiObjectRecord rec;
    rec.objectId = oid;
    rec.title = szContainerTitle;
    rec.tailNumber = szTailNumber ? szTailNumber : "N001AI";
    rec.airportIcao = szAirportID ? szAirportID : "LGAV";
    s->aiObjects[oid] = rec;
    enqueue_assigned_object_packet(s, RequestID, oid);
    ++s->lastPacketId;
    return S_OK;
}

SIMCONNECTAPI SimConnect_AICreateNonATCAircraft(HANDLE hSimConnect, const char* szContainerTitle,
                                                const char* szTailNumber, SIMCONNECT_DATA_INITPOSITION InitPos,
                                                SIMCONNECT_DATA_REQUEST_ID RequestID) {
    if (!hSimConnect || !szContainerTitle) return E_INVALIDARG;
    auto* s = reinterpret_cast<CleanSimConnectSession*>(hSimConnect);
    SIMCONNECT_OBJECT_ID oid = s->nextObjectId++;
    AiObjectRecord rec;
    rec.objectId = oid;
    rec.title = szContainerTitle;
    rec.tailNumber = szTailNumber ? szTailNumber : "N002AI";
    rec.initPos = InitPos;
    s->aiObjects[oid] = rec;
    enqueue_assigned_object_packet(s, RequestID, oid);
    ++s->lastPacketId;
    return S_OK;
}

SIMCONNECTAPI SimConnect_AIRemoveObject(HANDLE hSimConnect, SIMCONNECT_OBJECT_ID ObjectID,
                                        SIMCONNECT_DATA_REQUEST_ID RequestID) {
    (void)RequestID;
    if (!hSimConnect) return E_HANDLE;
    auto* s = reinterpret_cast<CleanSimConnectSession*>(hSimConnect);
    s->aiObjects.erase(ObjectID);
    ++s->lastPacketId;
    return S_OK;
}

SIMCONNECTAPI SimConnect_WeatherSetObservation(HANDLE hSimConnect, DWORD Seconds, const char* szMETAR) {
    (void)Seconds;
    if (!hSimConnect || !szMETAR) return E_INVALIDARG;
    auto* s = reinterpret_cast<CleanSimConnectSession*>(hSimConnect);
    s->lastMetar = szMETAR;
    ++s->lastPacketId;
    return S_OK;
}

SIMCONNECTAPI SimConnect_Text(HANDLE hSimConnect, SIMCONNECT_TEXT_TYPE type, float fTimeSeconds,
                              SIMCONNECT_CLIENT_EVENT_ID EventID, DWORD cbUnitSize, void* pDataSet) {
    (void)type; (void)fTimeSeconds; (void)EventID; (void)cbUnitSize;
    if (!hSimConnect || !pDataSet) return E_INVALIDARG;
    auto* s = reinterpret_cast<CleanSimConnectSession*>(hSimConnect);
    s->lastText = static_cast<const char*>(pDataSet);
    ++s->lastPacketId;
    return S_OK;
}
