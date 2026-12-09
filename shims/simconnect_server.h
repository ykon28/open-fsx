// Clean-room non-blocking Winsock2 TCP SimConnect telemetry server (127.0.0.1)
#pragma once
#include <winsock2.h>
#include <ws2tcpip.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <vector>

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
            if (n > 0 && jlen > 0) {
                send(clients_[i], json, jlen, 0);
            }
            ++i;
        }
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
};
