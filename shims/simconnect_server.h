// Clean-room non-blocking Winsock2 TCP SimConnect telemetry server (127.0.0.1)
#pragma once
#include <winsock2.h>
#include <ws2tcpip.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <vector>

struct SimConnectRemoteCmd {
    enum Type { CMD_NONE = 0, CMD_SET_POS, CMD_SET_WX, CMD_SET_TOD, CMD_EVENT };
    Type   type = CMD_NONE;
    double a = 0.0, b = 0.0, c = 0.0, d = 0.0;
    char   text[64] = {};
};

class CleanSimConnectServer {
public:
    bool start(uint16_t port = 5050) {
        WSADATA wsa = {};
        if (WSAStartup(MAKEWORD(2, 2), &wsa) != 0) return false;
        wsaStarted_ = true;

        listenSock_ = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
        if (listenSock_ == INVALID_SOCKET) return false;

        u_long nb = 1;
        ioctlsocket(listenSock_, FIONBIO, &nb);

        BOOL reuse = TRUE;
        setsockopt(listenSock_, SOL_SOCKET, SO_REUSEADDR, reinterpret_cast<const char*>(&reuse), sizeof(reuse));

        sockaddr_in addr = {};
        addr.sin_family = AF_INET;
        addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        addr.sin_port = htons(port);
        if (bind(listenSock_, reinterpret_cast<const sockaddr*>(&addr), sizeof(addr)) == SOCKET_ERROR) {
            closesocket(listenSock_);
            listenSock_ = INVALID_SOCKET;
            return false;
        }
        if (listen(listenSock_, 4) == SOCKET_ERROR) {
            closesocket(listenSock_);
            listenSock_ = INVALID_SOCKET;
            return false;
        }

        sockaddr_in bound = {};
        int blen = sizeof(bound);
        if (getsockname(listenSock_, reinterpret_cast<sockaddr*>(&bound), &blen) == 0) {
            port_ = ntohs(bound.sin_port);
        }
        return true;
    }

    uint16_t port() const { return port_; }
    bool isRunning() const { return listenSock_ != INVALID_SOCKET; }

    void pump(double lat, double lon, double alt, double kts,
              double hdg, double pitch, double bank, double vs, double rpm) {
        if (listenSock_ == INVALID_SOCKET) return;

        // Accept any pending clients
        for (;;) {
            SOCKET c = accept(listenSock_, nullptr, nullptr);
            if (c == INVALID_SOCKET) break;
            u_long nb = 1;
            ioctlsocket(c, FIONBIO, &nb);
            clients_.push_back(c);
        }

        char json[384];
        int jlen = _snprintf_s(
            json, sizeof(json), _TRUNCATE,
            "{\"lat\":%.6f,\"lon\":%.6f,\"alt\":%.2f,\"kts\":%.1f,\"hdg\":%.1f,\"pitch\":%.2f,\"bank\":%.2f,\"vs\":%.1f,\"rpm\":%.0f}\n",
            lat, lon, alt, kts, hdg, pitch, bank, vs, rpm);

        for (size_t i = 0; i < clients_.size();) {
            char rx[256] = {};
            int n = recv(clients_[i], rx, sizeof(rx) - 1, 0);
            if (n == 0 || (n < 0 && WSAGetLastError() != WSAEWOULDBLOCK)) {
                closesocket(clients_[i]);
                clients_.erase(clients_.begin() + i);
                continue;
            }
            if (n > 0) {
                rx[n] = '\0';
                // Parse optional inbound SimConnect control commands
                SimConnectRemoteCmd cmd;
                double p1 = 0, p2 = 0, p3 = 0, p4 = 0;
                int wxIdx = 0;
                char evName[64] = {};
                if (sscanf_s(rx, "SET_POS %lf %lf %lf %lf", &p1, &p2, &p3, &p4) == 4) {
                    cmd.type = SimConnectRemoteCmd::CMD_SET_POS;
                    cmd.a = p1; cmd.b = p2; cmd.c = p3; cmd.d = p4;
                    cmdQueue_.push_back(cmd);
                } else if (sscanf_s(rx, "SET_WX %d", &wxIdx) == 1) {
                    cmd.type = SimConnectRemoteCmd::CMD_SET_WX;
                    cmd.a = static_cast<double>(wxIdx);
                    cmdQueue_.push_back(cmd);
                } else if (sscanf_s(rx, "SET_TOD %lf", &p1) == 1) {
                    cmd.type = SimConnectRemoteCmd::CMD_SET_TOD;
                    cmd.a = p1;
                    cmdQueue_.push_back(cmd);
                } else if (sscanf_s(rx, "EVENT %63s", evName, static_cast<unsigned>(sizeof(evName))) == 1) {
                    cmd.type = SimConnectRemoteCmd::CMD_EVENT;
                    _snprintf_s(cmd.text, sizeof(cmd.text), _TRUNCATE, "%s", evName);
                    cmdQueue_.push_back(cmd);
                }
                if (jlen > 0) {
                    send(clients_[i], json, jlen, 0);
                }
            }
            ++i;
        }
    }

    bool pollCommand(SimConnectRemoteCmd& outCmd) {
        if (cmdQueue_.empty()) return false;
        outCmd = cmdQueue_.front();
        cmdQueue_.erase(cmdQueue_.begin());
        return true;
    }

    void stop() {
        for (SOCKET c : clients_) closesocket(c);
        clients_.clear();
        if (listenSock_ != INVALID_SOCKET) {
            closesocket(listenSock_);
            listenSock_ = INVALID_SOCKET;
        }
        if (wsaStarted_) {
            WSACleanup();
            wsaStarted_ = false;
        }
    }

    ~CleanSimConnectServer() { stop(); }

private:
    bool wsaStarted_ = false;
    SOCKET listenSock_ = INVALID_SOCKET;
    uint16_t port_ = 0;
    std::vector<SOCKET> clients_;
    std::vector<SimConnectRemoteCmd> cmdQueue_;
};

#pragma pack(push, 1)
struct FSX_MultiplayerPacket {
    uint32_t magic;      // 'FSXM' = 0x4653584D
    uint32_t peerId;
    int32_t  aircraftSlot; // 0=C172, 1=B737, 2=A321
    char     callsign[16];
    double   latDeg;
    double   lonDeg;
    double   altMeters;
    float    pitchDeg;
    float    bankDeg;
    float    headingDeg;
    float    airspeedKts;
    uint64_t timestampMs;
};
#pragma pack(pop)

class CleanMultiplayerNode {
public:
    bool start(uint16_t listenPort, const char* peerHost = nullptr, uint16_t peerPort = 0) {
        WSADATA wsa = {};
        if (WSAStartup(MAKEWORD(2, 2), &wsa) != 0) return false;
        wsaStarted_ = true;

        sock_ = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
        if (sock_ == INVALID_SOCKET) return false;

        u_long nb = 1;
        ioctlsocket(sock_, FIONBIO, &nb);

        BOOL reuse = TRUE;
        setsockopt(sock_, SOL_SOCKET, SO_REUSEADDR, reinterpret_cast<const char*>(&reuse), sizeof(reuse));

        sockaddr_in addr = {};
        addr.sin_family = AF_INET;
        addr.sin_addr.s_addr = htonl(INADDR_ANY);
        addr.sin_port = htons(listenPort);
        if (bind(sock_, reinterpret_cast<const sockaddr*>(&addr), sizeof(addr)) == SOCKET_ERROR) {
            closesocket(sock_);
            sock_ = INVALID_SOCKET;
            return false;
        }
        sockaddr_in bound = {};
        int blen = sizeof(bound);
        if (getsockname(sock_, reinterpret_cast<sockaddr*>(&bound), &blen) == 0) {
            listenPort_ = ntohs(bound.sin_port);
        }

        if (peerHost && peerHost[0] && peerPort > 0) {
            addPeer(peerHost, peerPort);
        }
        return true;
    }

    void addPeer(const char* host, uint16_t port) {
        sockaddr_in pa = {};
        pa.sin_family = AF_INET;
        pa.sin_port = htons(port);
        if (inet_pton(AF_INET, host, &pa.sin_addr) == 1) {
            targets_.push_back(pa);
        }
    }

    uint16_t port() const { return listenPort_; }
    bool isRunning() const { return sock_ != INVALID_SOCKET; }

    void sendPacket(const FSX_MultiplayerPacket& pkt) {
        if (sock_ == INVALID_SOCKET) return;
        for (const auto& t : targets_) {
            sendto(sock_, reinterpret_cast<const char*>(&pkt), sizeof(pkt), 0,
                   reinterpret_cast<const sockaddr*>(&t), sizeof(t));
        }
    }

    void pump(const FSX_MultiplayerPacket& localPkt, uint64_t nowMs, std::vector<FSX_MultiplayerPacket>& outPeers) {
        if (sock_ == INVALID_SOCKET) return;
        sendPacket(localPkt);

        for (;;) {
            FSX_MultiplayerPacket rx = {};
            sockaddr_in from = {};
            int flen = sizeof(from);
            int n = recvfrom(sock_, reinterpret_cast<char*>(&rx), sizeof(rx), 0,
                             reinterpret_cast<sockaddr*>(&from), &flen);
            if (n < static_cast<int>(sizeof(rx))) break;
            if (rx.magic != 0x4653584Du || rx.peerId == localPkt.peerId) continue;
            rx.timestampMs = nowMs;
            bool found = false;
            for (auto& p : peers_) {
                if (p.peerId == rx.peerId) { p = rx; found = true; break; }
            }
            if (!found) peers_.push_back(rx);
        }

        // Expire peers silent for > 5000 ms
        for (size_t i = 0; i < peers_.size();) {
            if (nowMs > peers_[i].timestampMs && (nowMs - peers_[i].timestampMs) > 5000ull) {
                peers_.erase(peers_.begin() + i);
            } else {
                ++i;
            }
        }
        outPeers = peers_;
    }

    void stop() {
        if (sock_ != INVALID_SOCKET) {
            closesocket(sock_);
            sock_ = INVALID_SOCKET;
        }
        peers_.clear();
        targets_.clear();
        if (wsaStarted_) {
            WSACleanup();
            wsaStarted_ = false;
        }
    }

    ~CleanMultiplayerNode() { stop(); }

private:
    bool wsaStarted_ = false;
    SOCKET sock_ = INVALID_SOCKET;
    uint16_t listenPort_ = 0;
    std::vector<sockaddr_in> targets_;
    std::vector<FSX_MultiplayerPacket> peers_;
};
