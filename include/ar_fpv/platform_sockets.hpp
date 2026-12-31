#pragma once

#include <cstddef>
#include <cstdint>
#include <mutex>

#if defined(_WIN32)
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <process.h>
#include <winsock2.h>
#include <ws2tcpip.h>
#else
#include <arpa/inet.h>
#include <cerrno>
#include <fcntl.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>
#endif

namespace ar_fpv::net {

#if defined(_WIN32)
using SocketHandle = SOCKET;
inline constexpr SocketHandle kInvalidSocket = INVALID_SOCKET;
using SockLen = int;
using SSize = int;
#else
using SocketHandle = int;
inline constexpr SocketHandle kInvalidSocket = -1;
using SockLen = socklen_t;
using SSize = ssize_t;
#endif

inline bool ensure_sockets_initialized() noexcept {
#if defined(_WIN32)
  static std::once_flag s_once;
  static bool s_ok = false;
  std::call_once(s_once, []() {
    WSADATA wsa{};
    s_ok = (::WSAStartup(MAKEWORD(2, 2), &wsa) == 0);
  });
  return s_ok;
#else
  return true;
#endif
}

inline void close_socket(SocketHandle s) noexcept {
  if (s == kInvalidSocket) return;
#if defined(_WIN32)
  ::closesocket(s);
#else
  ::close(s);
#endif
}

inline void shutdown_socket_rdwr(SocketHandle s) noexcept {
  if (s == kInvalidSocket) return;
#if defined(_WIN32)
  ::shutdown(s, SD_BOTH);
#else
  ::shutdown(s, SHUT_RDWR);
#endif
}

inline bool set_socket_nonblocking(SocketHandle s) noexcept {
  if (s == kInvalidSocket) return false;
#if defined(_WIN32)
  u_long mode = 1;
  return ::ioctlsocket(s, FIONBIO, &mode) == 0;
#else
  const int flags = ::fcntl(s, F_GETFL, 0);
  if (flags < 0) return false;
  return ::fcntl(s, F_SETFL, flags | O_NONBLOCK) == 0;
#endif
}

inline void set_socket_reuseaddr(SocketHandle s) noexcept {
  if (s == kInvalidSocket) return;
#if defined(_WIN32)
  const char yes = 1;
  ::setsockopt(s, SOL_SOCKET, SO_REUSEADDR, &yes, sizeof(yes));
#else
  const int yes = 1;
  ::setsockopt(s, SOL_SOCKET, SO_REUSEADDR, &yes, sizeof(yes));
#endif
}

inline void set_socket_buffer_sizes(SocketHandle s, int rcv_bytes, int snd_bytes) noexcept {
  if (s == kInvalidSocket) return;
#if defined(_WIN32)
  if (rcv_bytes > 0) {
    ::setsockopt(
        s, SOL_SOCKET, SO_RCVBUF, reinterpret_cast<const char*>(&rcv_bytes), sizeof(rcv_bytes));
  }
  if (snd_bytes > 0) {
    ::setsockopt(
        s, SOL_SOCKET, SO_SNDBUF, reinterpret_cast<const char*>(&snd_bytes), sizeof(snd_bytes));
  }
#else
  if (rcv_bytes > 0) {
    ::setsockopt(s, SOL_SOCKET, SO_RCVBUF, &rcv_bytes, sizeof(rcv_bytes));
  }
  if (snd_bytes > 0) {
    ::setsockopt(s, SOL_SOCKET, SO_SNDBUF, &snd_bytes, sizeof(snd_bytes));
  }
#endif
}

inline void apply_socket_nosigpipe(SocketHandle s) noexcept {
  if (s == kInvalidSocket) return;
#if defined(__APPLE__)
  const int yes = 1;
  ::setsockopt(s, SOL_SOCKET, SO_NOSIGPIPE, &yes, sizeof(yes));
#else
  (void)s;
#endif
}

inline void disable_udp_connreset(SocketHandle s) noexcept {
  if (s == kInvalidSocket) return;
#if defined(_WIN32)
  // Prevent ICMP Port Unreachable from a prior sendto() to an offline peer from
  // causing subsequent recvfrom() calls on the same UDP socket to fail with WSAECONNRESET.
  constexpr DWORD kSioUdpConnReset = _WSAIOW(IOC_VENDOR, 12);
  BOOL new_behavior = FALSE;
  DWORD bytes_returned = 0;
  (void)::WSAIoctl(
      s,
      kSioUdpConnReset,
      &new_behavior,
      sizeof(new_behavior),
      nullptr,
      0,
      &bytes_returned,
      nullptr,
      nullptr);
#else
  (void)s;
#endif
}

inline constexpr int send_no_sigpipe_flags() noexcept {
#if defined(__linux__) && defined(MSG_NOSIGNAL)
  return MSG_NOSIGNAL;
#else
  return 0;
#endif
}

inline SSize socket_send(SocketHandle s, const void* buf, std::size_t len) noexcept {
#if defined(_WIN32)
  return ::send(s, static_cast<const char*>(buf), static_cast<int>(len), 0);
#else
  return ::send(s, buf, len, send_no_sigpipe_flags());
#endif
}

inline SSize socket_recv(SocketHandle s, void* buf, std::size_t len) noexcept {
#if defined(_WIN32)
  return ::recv(s, static_cast<char*>(buf), static_cast<int>(len), 0);
#else
  return ::recv(s, buf, len, 0);
#endif
}

inline SSize socket_sendto(
    SocketHandle s,
    const void* buf,
    std::size_t len,
    const sockaddr* dst,
    SockLen dst_len) noexcept {
#if defined(_WIN32)
  return ::sendto(s, static_cast<const char*>(buf), static_cast<int>(len), 0, dst, dst_len);
#else
  return ::sendto(s, buf, len, 0, dst, dst_len);
#endif
}

inline SSize socket_recvfrom(
    SocketHandle s,
    void* buf,
    std::size_t len,
    sockaddr* src = nullptr,
    SockLen* src_len = nullptr) noexcept {
#if defined(_WIN32)
  while (true) {
    SockLen local_len = (src_len != nullptr) ? *src_len : 0;
    const int n = ::recvfrom(
        s,
        static_cast<char*>(buf),
        static_cast<int>(len),
        0,
        src,
        (src_len != nullptr) ? &local_len : nullptr);
    if (n == SOCKET_ERROR && ::WSAGetLastError() == WSAECONNRESET) {
      continue;
    }
    if (src_len != nullptr) {
      *src_len = local_len;
    }
    return n;
  }
#else
  return ::recvfrom(s, buf, len, 0, src, src_len);
#endif
}

inline int current_process_id() noexcept {
#if defined(_WIN32)
  return ::_getpid();
#else
  return static_cast<int>(::getpid());
#endif
}

}  // namespace ar_fpv::net
