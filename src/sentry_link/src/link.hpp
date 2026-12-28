#pragma once
// Packet transports to the chassis board. One transfer is one message.

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

namespace sentry_link
{
// The link is unusable and has to be reopened.
class LinkError : public std::runtime_error
{
public:
  using std::runtime_error::runtime_error;
};

class Link
{
public:
  virtual ~Link() = default;
  // One packet into `packet`, waiting at most `timeout`. Empty when none arrived.
  virtual std::optional<std::size_t> receive(
    std::chrono::milliseconds timeout, uint8_t* packet, std::size_t capacity) = 0;
  // Queues one packet without waiting for the board, unless the queue is full.
  virtual void send(const std::vector<uint8_t>& packet) = 0;
  // Waits at most `timeout` for queued packets to go out.
  virtual void drain(std::chrono::milliseconds timeout) = 0;
};

// The same packets as datagrams, to scripts/fake_board.py on this machine.
class UdpLink final : public Link
{
public:
  explicit UdpLink(uint16_t port);
  ~UdpLink() override;
  UdpLink(const UdpLink&) = delete;
  UdpLink& operator=(const UdpLink&) = delete;

  std::optional<std::size_t> receive(
    std::chrono::milliseconds timeout, uint8_t* packet, std::size_t capacity) override;
  void send(const std::vector<uint8_t>& packet) override;
  void drain(std::chrono::milliseconds) override {}

private:
  int fd_{-1};
};

// The board's USB vendor interface through libusb: no tty appears for it on Linux. Reads stay
// queued so a packet always has a transfer waiting for it; writes queue without waiting for the board.
class UsbLink final : public Link
{
public:
  static constexpr int kQueuedReads = 8;
  static constexpr int kQueuedWrites = 16;
  // How long a full write queue may wait before the board counts as gone.
  static constexpr std::chrono::milliseconds kWriteTimeout{100};

  // Finds the board by VID and PID and refuses one whose device release (bcdDevice) has another
  // major version than `protocol_version` or an older minor one (releaseCompatible).
  UsbLink(uint16_t vendor_id, uint16_t product_id, uint16_t protocol_version);
  ~UsbLink() override;
  UsbLink(const UsbLink&) = delete;
  UsbLink& operator=(const UsbLink&) = delete;

  std::optional<std::size_t> receive(
    std::chrono::milliseconds timeout, uint8_t* packet, std::size_t capacity) override;
  void send(const std::vector<uint8_t>& packet) override;
  void drain(std::chrono::milliseconds timeout) override;

  // libusb handles and transfer queues; defined in the source so this header needs no libusb.
  struct State;

private:
  void handleEvents(std::chrono::milliseconds timeout);
  std::unique_ptr<State> state_;
};
}  // namespace sentry_link
