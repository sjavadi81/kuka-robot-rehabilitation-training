#pragma once

// Header-only UDPwithKUKA (Java UdpDoubleSender compatible)
// Windows / Winsock2 + Eigen logging
//
// Java packet format (BIG_ENDIAN by default):
// int32  magic          0x55445044 ("UDPD")
// int16  version        1
// int16  count          number of doubles
// int32  sequence
// int64  timestampNanos
// then:  count x double (8 bytes each)
//
// NOTE: This class assumes BIG_ENDIAN for parsing/writing.
// If your Java sender uses LITTLE_ENDIAN, tell me and I’ll flip the helpers.

#include <winsock2.h>
#include <ws2tcpip.h>
#include <Eigen/Dense>

#include <cstdint>
#include <cstring>
#include <vector>
#include <string>
#include <fstream>
#include <algorithm>
#include <iostream>

#pragma comment(lib, "ws2_32.lib")

class UDPwithKUKA
{
public:
    UDPwithKUKA(double t_rec, double samplingTime, int SendNoData, int RecNoData)
        : _t_rec(t_rec),
          _samplingTime(samplingTime),
          _NoDataSend(SendNoData),
          _NoDataRec(RecNoData)
    {
        _itr = 0;
        _iiwaTime = 0.0;

        const int rows = int(_t_rec / _samplingTime + 1);
        _datReci.resize(rows, _NoDataRec);
        _datSend.resize(rows, std::max(0, _NoDataSend));
        _datReci.setZero();
        _datSend.setZero();

        // Java default payload <= 1400 bytes; 2048 is comfortable
        _rxBuf.resize(2048);
        _txBuf.resize(2048);
    }

    ~UDPwithKUKA()
    {
        // If you want auto-close on destruction, uncomment:
        // UDP_Close();
    }

    // Bind receiver socket to listenPort (must match Java remotePort)
    void UDP_Init(uint16_t listenPort = 9999)
    {
        WSADATA data;
        WORD version = MAKEWORD(2, 2);

        int wsOk = WSAStartup(version, &data);
        if (wsOk != 0)
        {
            std::cout << "Can't Start Winsock!\n";
            return;
        }

        _sock = socket(AF_INET, SOCK_DGRAM, 0);
        if (_sock == INVALID_SOCKET)
        {
            std::cout << "socket() failed: " << WSAGetLastError() << "\n";
            WSACleanup();
            return;
        }

        _addr.sin_family = AF_INET;
        _addr.sin_addr.s_addr = htonl(INADDR_ANY);
        _addr.sin_port = htons(listenPort);

        if (::bind(_sock, (sockaddr*)&_addr, sizeof(_addr)) == SOCKET_ERROR)
        {
            std::cout << "Can't bind socket! " << WSAGetLastError() << "\n";
            closesocket(_sock);
            _sock = INVALID_SOCKET;
            WSACleanup();
            return;
        }
    }

    // Save + close socket + cleanup
    void UDP_Close(const std::string& filename = "UDPDATA.m")
    {
        saveData(filename);

        if (_sock != INVALID_SOCKET)
        {
            closesocket(_sock);
            _sock = INVALID_SOCKET;
        }
        WSACleanup();
    }

    // Receive one UDP datagram and decode Java-format doubles.
    // RecievedData must have size >= _NoDataRec.
    // Returns number of doubles decoded (capped to _NoDataRec), or 0 on failure.
    int UDP_Recieve(double RecievedData[])
    {
        if (_sock == INVALID_SOCKET) return 0;

        int bytesIn = recvfrom(_sock,
                               (char*)_rxBuf.data(),
                               (int)_rxBuf.size(),
                               0,
                               (sockaddr*)&_client,
                               &_clientLen);

        if (bytesIn == SOCKET_ERROR)
        {
            std::cout << "Error receiving: " << WSAGetLastError() << "\n";
            return 0;
        }
        if (bytesIn < HEADER_BYTES) return 0;

        const uint8_t* p = _rxBuf.data();

        uint32_t magic = read_u32_be(p); p += 4;
        uint16_t ver   = read_u16_be(p); p += 2;
        uint16_t count = read_u16_be(p); p += 2;
        uint32_t seq   = read_u32_be(p); p += 4;
        uint64_t tNano = read_u64_be(p); p += 8;

        if (magic != MAGIC || ver != VERSION)
        {
            return 0;
        }

        int expected = HEADER_BYTES + int(count) * 8;
        if (bytesIn < expected)
        {
            return 0; // truncated packet
        }

        _lastSeq = seq;
        _lastTimestampNanos = tNano;
        _lastCount = count;

        // Decode payload into RecievedData (cap to avoid overflow)
        int n = std::min<int>(count, _NoDataRec);
        for (int i = 0; i < n; i++)
        {
            RecievedData[i] = read_f64_be(p);
            p += 8;
        }

        // Keep old behavior: assume RecievedData[1] is robot time if present
        if (n > 1) _iiwaTime = RecievedData[1];

        // Record incoming data at row _itr (same as your old logic)
        if (_iiwaTime <= _t_rec && _itr < _datReci.rows())
        {
            for (int i = 0; i < n; i++)
            {
                _datReci(_itr, i) = RecievedData[i];
            }
        }

        return n;
    }

    // Optional: send Java-format packet back to the last sender (_client).
    // Only needed if you want PC->robot. Safe to ignore/remove.
    // Returns number of doubles sent.
    int UDP_Send(const double SendData[], int count)
    {
        if (_sock == INVALID_SOCKET) return 0;
        if (count <= 0) return 0;
        if (_client.sin_family != AF_INET) return 0; // no client known yet

        int n = std::min(count, _NoDataSend);
        if (n <= 0) return 0;

        int bytesOut = HEADER_BYTES + n * 8;
        if ((int)_txBuf.size() < bytesOut) _txBuf.resize(bytesOut);

        uint8_t* p = _txBuf.data();

        write_u32_be(p, MAGIC);   p += 4;
        write_u16_be(p, VERSION); p += 2;
        write_u16_be(p, (uint16_t)n); p += 2;

        write_u32_be(p, _pcSeq++); p += 4;
        write_u64_be(p, 0ULL);     p += 8; // you can put a timestamp if you want

        for (int i = 0; i < n; i++)
        {
            write_f64_be(p, SendData[i]);
            p += 8;
        }

        int sendOk = sendto(_sock,
                            (const char*)_txBuf.data(),
                            bytesOut,
                            0,
                            (sockaddr*)&_client,
                            _clientLen);

        if (sendOk == SOCKET_ERROR)
        {
            std::cout << "sendto failed: " << WSAGetLastError() << "\n";
            return 0;
        }

        // Record outgoing data (same row index as receive), then increment _itr like your old code
        if (_iiwaTime <= _t_rec && _itr < _datSend.rows())
        {
            for (int i = 0; i < n; i++)
            {
                _datSend(_itr, i) = SendData[i];
            }
        }

        _itr++;
        return n;
    }

    // Save matrices into MATLAB .m file (same style as your original)
    void saveData(const std::string& filename = "UDPDATA.m")
    {
        std::ofstream myfile(filename);
        myfile << "datReci=[" << _datReci << "];\n";
        myfile << "datSend=[" << _datSend << "];\n";
        myfile << "itr=[" << _itr << "];\n";
        myfile.close();
        std::cout << "\n\n\t************Data was written successfully************\n";
    }

    // ---- Metadata getters ----
    uint32_t lastSequence() const { return _lastSeq; }
    uint64_t lastTimestampNanos() const { return _lastTimestampNanos; }
    uint16_t lastCount() const { return _lastCount; }
    int iteration() const { return _itr; }
    double iiwaTime() const { return _iiwaTime; }

private:
    // ---- Java protocol constants ----
    static constexpr uint32_t MAGIC = 0x55445044; // "UDPD"
    static constexpr uint16_t VERSION = 1;
    static constexpr int HEADER_BYTES = 20;

    // ---- BIG_ENDIAN readers ----
    static uint16_t read_u16_be(const uint8_t* p)
    {
        return (uint16_t(p[0]) << 8) | uint16_t(p[1]);
    }

    static uint32_t read_u32_be(const uint8_t* p)
    {
        return (uint32_t(p[0]) << 24) |
               (uint32_t(p[1]) << 16) |
               (uint32_t(p[2]) << 8)  |
               uint32_t(p[3]);
    }

    static uint64_t read_u64_be(const uint8_t* p)
    {
        return (uint64_t(p[0]) << 56) |
               (uint64_t(p[1]) << 48) |
               (uint64_t(p[2]) << 40) |
               (uint64_t(p[3]) << 32) |
               (uint64_t(p[4]) << 24) |
               (uint64_t(p[5]) << 16) |
               (uint64_t(p[6]) << 8)  |
               uint64_t(p[7]);
    }

    static double read_f64_be(const uint8_t* p)
    {
        uint64_t u = read_u64_be(p);
        double d;
        std::memcpy(&d, &u, sizeof(double));
        return d;
    }

    // ---- BIG_ENDIAN writers (optional send) ----
    static void write_u16_be(uint8_t* p, uint16_t v)
    {
        p[0] = uint8_t((v >> 8) & 0xFF);
        p[1] = uint8_t(v & 0xFF);
    }

    static void write_u32_be(uint8_t* p, uint32_t v)
    {
        p[0] = uint8_t((v >> 24) & 0xFF);
        p[1] = uint8_t((v >> 16) & 0xFF);
        p[2] = uint8_t((v >> 8) & 0xFF);
        p[3] = uint8_t(v & 0xFF);
    }

    static void write_u64_be(uint8_t* p, uint64_t v)
    {
        p[0] = uint8_t((v >> 56) & 0xFF);
        p[1] = uint8_t((v >> 48) & 0xFF);
        p[2] = uint8_t((v >> 40) & 0xFF);
        p[3] = uint8_t((v >> 32) & 0xFF);
        p[4] = uint8_t((v >> 24) & 0xFF);
        p[5] = uint8_t((v >> 16) & 0xFF);
        p[6] = uint8_t((v >> 8) & 0xFF);
        p[7] = uint8_t(v & 0xFF);
    }

    static void write_f64_be(uint8_t* p, double v)
    {
        uint64_t u;
        std::memcpy(&u, &v, sizeof(double));
        write_u64_be(p, u);
    }

private:
    // ---- Networking ----
    SOCKET _sock = INVALID_SOCKET;
    sockaddr_in _addr{};
    sockaddr_in _client{};
    int _clientLen = sizeof(_client);

    // ---- Logging / timing ----
    int _itr = 0;
    double _t_rec = 0.0;
    double _samplingTime = 0.0;
    int _NoDataSend = 0;
    int _NoDataRec = 0;
    double _iiwaTime = 0.0;

    // decoded header (last packet)
    uint32_t _lastSeq = 0;
    uint64_t _lastTimestampNanos = 0;
    uint16_t _lastCount = 0;

    // Optional send seq
    uint32_t _pcSeq = 0;

    // buffers
    std::vector<uint8_t> _rxBuf;
    std::vector<uint8_t> _txBuf;

    // recorded matrices
    Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> _datReci;
    Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> _datSend;
};
