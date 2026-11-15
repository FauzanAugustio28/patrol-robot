// udp.h - pembungkus UDP non-blocking (Linux / POSIX)
#pragma once
#include <cstdint>
#include <cstdio>
#include <cstring>

#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

class UdpSocket {
public:
    ~UdpSocket() { close(); }

    // Buka socket UDP dan bind ke semua antarmuka pada localPort (non-blocking).
    bool open(uint16_t localPort)
    {
        s_ = ::socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
        if (s_ < 0) { return false; }

        sockaddr_in a;
        std::memset(&a, 0, sizeof a);
        a.sin_family      = AF_INET;
        a.sin_addr.s_addr = htonl(INADDR_ANY);
        a.sin_port        = htons(localPort);
        if (::bind(s_, (sockaddr *)&a, sizeof a) != 0) { close(); return false; }

        fcntl(s_, F_SETFL, fcntl(s_, F_GETFL, 0) | O_NONBLOCK);
        return true;
    }

    bool sendTo(const char *ip, uint16_t port, const void *data, int len)
    {
        sockaddr_in a;
        std::memset(&a, 0, sizeof a);
        a.sin_family = AF_INET;
        a.sin_port   = htons(port);
        if (inet_pton(AF_INET, ip, &a.sin_addr) != 1) { return false; }
        return ::sendto(s_, data, len, 0, (sockaddr *)&a, sizeof a) == len;
    }

    // Return jumlah byte, atau -1 jika tidak ada data.
    int recv(void *buf, int cap)
    {
        int n = (int)::recvfrom(s_, buf, cap, 0, nullptr, nullptr);
        return n > 0 ? n : -1;
    }

    void close()
    {
        if (s_ >= 0) { ::close(s_); s_ = -1; }
    }

private:
    int s_ = -1;
};
