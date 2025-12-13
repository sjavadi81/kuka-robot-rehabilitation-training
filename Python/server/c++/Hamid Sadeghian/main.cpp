// main.cpp  (Windows / Winsock)
#include <winsock2.h>
#include <ws2tcpip.h>
#include <cstdint>
#include <iostream>
#include <vector>
#include <iomanip>

#pragma comment(lib, "ws2_32.lib")

static constexpr uint32_t MAGIC = 0x55445044; // "UDPD"
static constexpr uint16_t VERSION = 1;
static constexpr int HEADER_BYTES = 20;

// ---- Endianness helpers ----
// Java sender default constructor uses BIG_ENDIAN.
// If you used LITTLE_ENDIAN in Java, flip these.
static inline uint16_t read_u16_be(const uint8_t* p) {
    return (uint16_t(p[0]) << 8) | uint16_t(p[1]);
}
static inline uint32_t read_u32_be(const uint8_t* p) {
    return (uint32_t(p[0]) << 24) | (uint32_t(p[1]) << 16) | (uint32_t(p[2]) << 8) | uint32_t(p[3]);
}
static inline uint64_t read_u64_be(const uint8_t* p) {
    return (uint64_t(p[0]) << 56) | (uint64_t(p[1]) << 48) | (uint64_t(p[2]) << 40) | (uint64_t(p[3]) << 32) |
           (uint64_t(p[4]) << 24) | (uint64_t(p[5]) << 16) | (uint64_t(p[6]) << 8)  | uint64_t(p[7]);
}
static inline double read_f64_be(const uint8_t* p) {
    uint64_t u = read_u64_be(p);
    double d;
    static_assert(sizeof(double) == sizeof(uint64_t), "double must be 8 bytes");
    std::memcpy(&d, &u, sizeof(double));
    return d;
}

int main() {
    // ---- Configure receiver ----
    const uint16_t listenPort = 9999;      // PC binds here (match Java remotePort)
    const int maxUdpBytes = 2048;          // enough for header + payload (Java uses <= 1400 by default)

    // ---- Winsock init ----
    WSADATA wsa;
    if (WSAStartup(MAKEWORD(2,2), &wsa) != 0) {
        std::cerr << "WSAStartup failed\n";
        return 1;
    }

    SOCKET sock = socket(AF_INET, SOCK_DGRAM, 0);
    if (sock == INVALID_SOCKET) {
        std::cerr << "socket() failed\n";
        WSACleanup();
        return 1;
    }

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_ANY);
    addr.sin_port = htons(listenPort);

    if (bind(sock, (sockaddr*)&addr, sizeof(addr)) == SOCKET_ERROR) {
        std::cerr << "bind() failed: " << WSAGetLastError() << "\n";
        closesocket(sock);
        WSACleanup();
        return 1;
    }

    std::cout << "Listening UDP on port " << listenPort << " ...\n";

    std::vector<uint8_t> buf(maxUdpBytes);

    sockaddr_in from{};
    int fromLen = sizeof(from);

    while (true) {
        int bytesIn = recvfrom(sock, (char*)buf.data(), (int)buf.size(), 0, (sockaddr*)&from, &fromLen);
        if (bytesIn == SOCKET_ERROR) {
            std::cerr << "recvfrom error: " << WSAGetLastError() << "\n";
            continue;
        }
        if (bytesIn < HEADER_BYTES) {
            std::cerr << "Packet too small: " << bytesIn << " bytes\n";
            continue;
        }

        const uint8_t* p = buf.data();

        uint32_t magic   = read_u32_be(p);      p += 4;
        uint16_t ver     = read_u16_be(p);      p += 2;
        uint16_t count   = read_u16_be(p);      p += 2;
        uint32_t seq     = read_u32_be(p);      p += 4;
        uint64_t tNanos  = read_u64_be(p);      p += 8;

        if (magic != MAGIC) {
            std::cerr << "Bad MAGIC: 0x" << std::hex << magic << std::dec << "\n";
            continue;
        }
        if (ver != VERSION) {
            std::cerr << "Unsupported VERSION: " << ver << "\n";
            continue;
        }

        int expectedBytes = HEADER_BYTES + int(count) * 8;
        if (bytesIn < expectedBytes) {
            std::cerr << "Truncated packet. got=" << bytesIn << " expected>=" << expectedBytes << "\n";
            continue;
        }

        std::vector<double> data(count);
        for (int i = 0; i < count; i++) {
            data[i] = read_f64_be(p);
            p += 8;
        }

        char ipStr[INET_ADDRSTRLEN]{};
        inet_ntop(AF_INET, &from.sin_addr, ipStr, sizeof(ipStr));
        uint16_t senderPort = ntohs(from.sin_port);

        // ---- Print (example) ----
        std::cout << "From " << ipStr << ":" << senderPort
                  << " seq=" << seq
                  << " tNanos=" << tNanos
                  << " count=" << count
                  << " data[0..min(5)]=";

        int show = std::min<int>(count, 6);
        std::cout << std::setprecision(10);
        for (int i = 0; i < show; i++) std::cout << data[i] << " ";
        std::cout << "\n";
    }

    // (unreachable here, but kept for completeness)
    closesocket(sock);
    WSACleanup();
    return 0;
}
