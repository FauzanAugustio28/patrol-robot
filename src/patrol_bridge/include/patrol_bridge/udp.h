// udp.h - pembungkus UDP non-blocking (Linux / POSIX)
#pragma once
#include <cerrno>
#include <cstdint>
#include <cstring>

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

class UdpSocket {
public:
    UdpSocket() = default;
    ~UdpSocket() { close(); }
    UdpSocket(const UdpSocket &) = delete;
    UdpSocket &operator=(const UdpSocket &) = delete;

    static bool resolveIpv4(const char *ip, uint16_t port, sockaddr_in &out)
    {
        if (!ip || port == 0U) { return false; }
        std::memset(&out, 0, sizeof(out));
        out.sin_family = AF_INET;
        out.sin_port   = htons(port);
        return ::inet_pton(AF_INET, ip, &out.sin_addr) == 1;
    }

    // Buka socket UDP dan bind ke semua antarmuka pada localPort (non-blocking).
    bool open(uint16_t localPort)
    {
        close();
        s_ = ::socket(AF_INET, SOCK_DGRAM | SOCK_NONBLOCK | SOCK_CLOEXEC, IPPROTO_UDP);
        if (s_ < 0) { return false; }

        sockaddr_in a{};
        a.sin_family      = AF_INET;
        a.sin_addr.s_addr = htonl(INADDR_ANY);
        a.sin_port        = htons(localPort);
        if (::bind(s_, reinterpret_cast<const sockaddr *>(&a), sizeof(a)) != 0) {
            close();
            return false;
        }
        return true;
    }

    bool sendTo(const sockaddr_in &dst, const void *data, int len) const
    {
        if (s_ < 0 || !data || len <= 0) { return false; }
        const ssize_t sent = ::sendto(s_, data, static_cast<size_t>(len), 0,
                                      reinterpret_cast<const sockaddr *>(&dst), sizeof(dst));
        return sent == static_cast<ssize_t>(len);
    }

    bool sendTo(const char *ip, uint16_t port, const void *data, int len) const
    {
        sockaddr_in a{};
        if (!resolveIpv4(ip, port, a)) { return false; }
        return sendTo(a, data, len);
    }

    // Return panjang datagram sebenarnya (bisa > cap jika terpotong), atau -1 jika kosong/error.
    int recv(void *buf, int cap) const
    {
        if (s_ < 0 || !buf || cap <= 0) { return -1; }
        for (;;) {
            const ssize_t n = ::recvfrom(s_, buf, static_cast<size_t>(cap), MSG_TRUNC, nullptr, nullptr);
            if (n > 0) { return static_cast<int>(n); }
            if (n < 0 && errno == EINTR) { continue; }
            return -1;
        }
    }

    void close()
    {
        if (s_ >= 0) {
            ::close(s_);
            s_ = -1;
        }
    }

private:
    int s_ = -1;
};
