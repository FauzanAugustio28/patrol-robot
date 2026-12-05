// udp.hpp - Minimal RAII non-blocking IPv4 UDP socket (Linux/POSIX).
#pragma once

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
#include <cstddef>
#include <cstdint>
#include <cstring>

namespace patrol_bridge
{

class UdpSocket
{
public:
  UdpSocket() = default;
  ~UdpSocket() {close();}
  UdpSocket(const UdpSocket &) = delete;
  UdpSocket & operator=(const UdpSocket &) = delete;
  UdpSocket(UdpSocket &&) = delete;
  UdpSocket & operator=(UdpSocket &&) = delete;

  static bool resolveIpv4(const char * ip, uint16_t port, sockaddr_in & out) noexcept
  {
    if (!ip || port == 0U) {return false;}
    std::memset(&out, 0, sizeof(out));
    out.sin_family = AF_INET;
    out.sin_port = htons(port);
    return ::inet_pton(AF_INET, ip, &out.sin_addr) == 1;
  }

  bool open(uint16_t local_port) noexcept
  {
    close();
    fd_ = ::socket(AF_INET, SOCK_DGRAM | SOCK_NONBLOCK | SOCK_CLOEXEC, IPPROTO_UDP);
    if (fd_ < 0) {return false;}
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_ANY);
    addr.sin_port = htons(local_port);
    if (::bind(fd_, reinterpret_cast<const sockaddr *>(&addr), sizeof(addr)) != 0) {
      close();
      return false;
    }
    return true;
  }

  bool sendTo(const sockaddr_in & dst, const void * data, size_t len) const noexcept
  {
    if (fd_ < 0 || !data || len == 0U) {return false;}
    return ::sendto(fd_, data, len, 0, reinterpret_cast<const sockaddr *>(&dst), sizeof(dst)) ==
           static_cast<ssize_t>(len);
  }

  // Returns full datagram length (MSG_TRUNC detects oversized packets), or -1 if empty/error.
  int recv(void * buf, size_t cap) const noexcept
  {
    if (fd_ < 0 || !buf || cap == 0U) {return -1;}
    while (true) {
      const ssize_t n = ::recvfrom(fd_, buf, cap, MSG_TRUNC, nullptr, nullptr);
      if (n > 0) {return static_cast<int>(n);}
      if (n < 0 && errno == EINTR) {continue;}
      return -1;
    }
  }

  void close() noexcept
  {
    if (fd_ >= 0) {::close(fd_); fd_ = -1;}
  }

private:
  int fd_ = -1;
};

}  // namespace patrol_bridge
