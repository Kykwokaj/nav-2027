#include "link.hpp"

#include <arpa/inet.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cstring>

namespace sentry_link
{
namespace
{
std::string lastError(const char* what)
{
  return std::string(what) + ": " + std::strerror(errno);
}
}  // namespace

UdpLink::UdpLink(uint16_t port)
{
  fd_ = ::socket(AF_INET, SOCK_DGRAM, 0);
  if (fd_ < 0) throw LinkError(lastError("open UDP socket"));
  sockaddr_in peer{};
  peer.sin_family = AF_INET;
  peer.sin_port = htons(port);
  peer.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  if (::connect(fd_, reinterpret_cast<const sockaddr*>(&peer), sizeof(peer)) != 0) {
    const auto message = lastError("connect UDP socket");
    ::close(fd_);
    throw LinkError(message);
  }
}

UdpLink::~UdpLink()
{
  ::close(fd_);
}

std::optional<std::size_t> UdpLink::receive(
  std::chrono::milliseconds timeout, uint8_t* packet, std::size_t capacity)
{
  pollfd wait{fd_, POLLIN, 0};
  const int ready = ::poll(&wait, 1, static_cast<int>(std::max<int64_t>(timeout.count(), 0)));
  if (ready == 0 || (ready < 0 && errno == EINTR)) return std::nullopt;
  if (ready < 0) throw LinkError(lastError("wait for UDP packet"));
  const ssize_t size = ::recv(fd_, packet, capacity, 0);
  if (size < 0) throw LinkError(lastError("read UDP packet"));
  return static_cast<std::size_t>(size);
}

void UdpLink::send(const std::vector<uint8_t>& packet)
{
  if (::send(fd_, packet.data(), packet.size(), 0) < 0) throw LinkError(lastError("send UDP packet"));
}
}  // namespace sentry_link
