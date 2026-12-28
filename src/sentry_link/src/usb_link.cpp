#include "link.hpp"
#include "protocol.hpp"

#include <libusb.h>

#include <algorithm>
#include <array>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <stdexcept>
#include <string>
#include <thread>

namespace sentry_link
{
using Clock = std::chrono::steady_clock;

namespace
{
constexpr int kConfiguration = 1;
constexpr auto kReselectPause = std::chrono::milliseconds(50);
}  // namespace

struct UsbLink::State
{
  struct Read
  {
    State* state{};
    libusb_transfer* transfer{};
    std::array<unsigned char, kMaxPacketBytes> buffer{};
    bool active{false};
  };

  libusb_context* context{};
  libusb_device_handle* handle{};
  bool claimed{false};
  unsigned char in_endpoint{};
  unsigned char out_endpoint{};
  std::array<Read, kQueuedReads> reads{};
  std::deque<Read*> completed;
  int pending_writes{0};
  std::string write_error;

  ~State();
};

namespace
{
std::string usbError(const char* what, int code)
{
  return std::string(what) + ": " + libusb_error_name(code);
}

const char* statusName(libusb_transfer_status status)
{
  switch (status) {
    case LIBUSB_TRANSFER_COMPLETED: return "completed";
    case LIBUSB_TRANSFER_ERROR: return "transfer error";
    case LIBUSB_TRANSFER_TIMED_OUT: return "timed out";
    case LIBUSB_TRANSFER_CANCELLED: return "cancelled";
    case LIBUSB_TRANSFER_STALL: return "endpoint stalled";
    case LIBUSB_TRANSFER_NO_DEVICE: return "board disconnected";
    case LIBUSB_TRANSFER_OVERFLOW: return "packet larger than the buffer";
  }
  return "unknown status";
}

// Deselects and reselects the board's configuration. After an earlier open, the board's bulk IN can
// stay stuck: open and claim succeed but no packet ever arrives (fleet-2027#146). This clears it and
// is harmless on a healthy board. It must run before claiming, with no kernel driver bound.
void reselectConfiguration(libusb_device_handle* handle)
{
  libusb_config_descriptor* config = nullptr;
  // Fails on a board left unconfigured, which has no driver to detach either.
  if (libusb_get_active_config_descriptor(libusb_get_device(handle), &config) == 0) {
    const int interfaces = config->bNumInterfaces;
    libusb_free_config_descriptor(config);
    for (int i = 0; i < interfaces; ++i) {
      if (libusb_kernel_driver_active(handle, i) != 1) continue;
      const int rc = libusb_detach_kernel_driver(handle, i);
      if (rc != 0) throw LinkError(usbError("detach kernel driver from board", rc));
    }
  }
  int rc = libusb_set_configuration(handle, -1);
  if (rc != 0) throw LinkError(usbError("deselect board configuration", rc));
  std::this_thread::sleep_for(kReselectPause);
  rc = libusb_set_configuration(handle, kConfiguration);
  if (rc != 0) throw LinkError(usbError("reselect board configuration", rc));
}

std::string hex4(uint16_t value)
{
  char text[8];
  std::snprintf(text, sizeof(text), "%04x", value);
  return text;
}

void LIBUSB_CALL onRead(libusb_transfer* transfer)
{
  auto* read = static_cast<UsbLink::State::Read*>(transfer->user_data);
  read->active = false;
  read->state->completed.push_back(read);
}

// The transfer and its buffer free themselves after this returns (LIBUSB_TRANSFER_FREE_*).
void LIBUSB_CALL onWrite(libusb_transfer* transfer)
{
  auto* state = static_cast<UsbLink::State*>(transfer->user_data);
  --state->pending_writes;
  if (transfer->status != LIBUSB_TRANSFER_COMPLETED && state->write_error.empty()) {
    state->write_error = std::string("write to board: ") + statusName(transfer->status);
  }
}

void pumpEvents(libusb_context* context, std::chrono::microseconds timeout)
{
  timeval wait{};
  wait.tv_sec = static_cast<time_t>(timeout.count() / 1000000);
  wait.tv_usec = static_cast<suseconds_t>(timeout.count() % 1000000);
  const int rc = libusb_handle_events_timeout_completed(context, &wait, nullptr);
  if (rc < 0 && rc != LIBUSB_ERROR_INTERRUPTED) throw LinkError(usbError("USB events", rc));
}
}  // namespace

UsbLink::State::~State()
{
  // In-flight transfers must finish or be cancelled before they are freed or the device closes.
  for (auto& read : reads) {
    if (read.active) libusb_cancel_transfer(read.transfer);
  }
  const auto deadline = Clock::now() + std::chrono::milliseconds(200);
  const auto busy = [this] {
    return pending_writes > 0 || std::any_of(reads.begin(), reads.end(), [](const Read& r) { return r.active; });
  };
  while (context != nullptr && busy() && Clock::now() < deadline) {
    try {
      pumpEvents(context, std::chrono::milliseconds(10));
    } catch (const LinkError&) {
      break;
    }
  }
  for (auto& read : reads) {
    // A transfer still in flight cannot be freed safely; leaking it is the lesser harm at shutdown.
    if (read.transfer != nullptr && !read.active) libusb_free_transfer(read.transfer);
  }
  if (claimed) libusb_release_interface(handle, 0);
  if (handle != nullptr) libusb_close(handle);
  if (context != nullptr) libusb_exit(context);
}

UsbLink::UsbLink(uint16_t vendor_id, uint16_t product_id, uint16_t protocol_version)
: state_(std::make_unique<State>())
{
  auto& s = *state_;
  int rc = libusb_init(&s.context);
  if (rc != 0) {
    s.context = nullptr;
    throw LinkError(usbError("start libusb", rc));
  }

  libusb_device** devices = nullptr;
  const ssize_t count = libusb_get_device_list(s.context, &devices);
  if (count < 0) throw LinkError(usbError("list USB devices", static_cast<int>(count)));
  libusb_device* found = nullptr;
  uint16_t release = 0;
  for (ssize_t i = 0; i < count; ++i) {
    libusb_device_descriptor descriptor{};
    if (libusb_get_device_descriptor(devices[i], &descriptor) == 0 &&
        descriptor.idVendor == vendor_id && descriptor.idProduct == product_id) {
      found = devices[i];
      release = descriptor.bcdDevice;
      break;
    }
  }
  if (found == nullptr) {
    libusb_free_device_list(devices, 1);
    throw LinkError("no board at USB " + hex4(vendor_id) + ":" + hex4(product_id));
  }
  if (!releaseCompatible(release, protocol_version)) {
    libusb_free_device_list(devices, 1);
    throw LinkError("board protocol 0x" + hex4(release) + ", this build needs 0x" + hex4(protocol_version) +
                    " or a later minor version of it: flash matching firmware");
  }
  rc = libusb_open(found, &s.handle);
  libusb_free_device_list(devices, 1);
  if (rc != 0) {
    s.handle = nullptr;
    throw LinkError(usbError("open board", rc));
  }
  reselectConfiguration(s.handle);
  libusb_set_auto_detach_kernel_driver(s.handle, 1);
  rc = libusb_claim_interface(s.handle, 0);
  if (rc != 0) throw LinkError(usbError("claim board interface", rc));
  s.claimed = true;

  libusb_config_descriptor* config = nullptr;
  rc = libusb_get_active_config_descriptor(libusb_get_device(s.handle), &config);
  if (rc != 0) throw LinkError(usbError("read board configuration", rc));
  for (int a = 0; config->bNumInterfaces > 0 && a < config->interface[0].num_altsetting; ++a) {
    const auto& setting = config->interface[0].altsetting[a];
    for (int e = 0; e < setting.bNumEndpoints; ++e) {
      const auto& endpoint = setting.endpoint[e];
      if ((endpoint.bmAttributes & LIBUSB_TRANSFER_TYPE_MASK) != LIBUSB_TRANSFER_TYPE_BULK) continue;
      if ((endpoint.bEndpointAddress & LIBUSB_ENDPOINT_IN) != 0) {
        if (s.in_endpoint == 0) s.in_endpoint = endpoint.bEndpointAddress;
      } else if (s.out_endpoint == 0) {
        s.out_endpoint = endpoint.bEndpointAddress;
      }
    }
  }
  libusb_free_config_descriptor(config);
  if (s.in_endpoint == 0 || s.out_endpoint == 0) throw LinkError("board has no bulk endpoint pair");

  for (auto& read : s.reads) {
    read.state = &s;
    read.transfer = libusb_alloc_transfer(0);
    if (read.transfer == nullptr) throw LinkError("allocate USB read");
    libusb_fill_bulk_transfer(read.transfer, s.handle, s.in_endpoint, read.buffer.data(),
                              static_cast<int>(read.buffer.size()), onRead, &read, 0);
    rc = libusb_submit_transfer(read.transfer);
    if (rc != 0) throw LinkError(usbError("queue USB read", rc));
    read.active = true;
  }
}

UsbLink::~UsbLink() = default;

void UsbLink::handleEvents(std::chrono::milliseconds timeout)
{
  pumpEvents(state_->context, std::max(timeout, std::chrono::milliseconds(0)));
  if (!state_->write_error.empty()) throw LinkError(state_->write_error);
}

std::optional<std::size_t> UsbLink::receive(
  std::chrono::milliseconds timeout, uint8_t* packet, std::size_t capacity)
{
  auto& s = *state_;
  const auto deadline = Clock::now() + timeout;
  while (s.completed.empty()) {
    const auto remaining = std::chrono::duration_cast<std::chrono::milliseconds>(deadline - Clock::now());
    handleEvents(std::max(remaining, std::chrono::milliseconds(0)));
    if (remaining.count() <= 0) break;
  }
  if (s.completed.empty()) return std::nullopt;

  State::Read* read = s.completed.front();
  s.completed.pop_front();
  const auto status = read->transfer->status;
  if (status != LIBUSB_TRANSFER_COMPLETED) throw LinkError(std::string("read from board: ") + statusName(status));
  const auto size = static_cast<std::size_t>(read->transfer->actual_length);
  const bool fits = size <= capacity;
  if (fits) std::memcpy(packet, read->buffer.data(), size);
  const int rc = libusb_submit_transfer(read->transfer);
  if (rc != 0) throw LinkError(usbError("queue USB read", rc));
  read->active = true;
  if (!fits) return std::nullopt;
  return size;
}

void UsbLink::send(const std::vector<uint8_t>& packet)
{
  auto& s = *state_;
  if (packet.empty() || packet.size() >= kMaxPacketBytes) {
    throw std::invalid_argument("a message must fit in one short USB packet");
  }
  handleEvents(std::chrono::milliseconds(0));
  if (s.pending_writes >= kQueuedWrites) {
    const auto deadline = Clock::now() + kWriteTimeout;
    while (s.pending_writes >= kQueuedWrites && Clock::now() < deadline) {
      handleEvents(std::chrono::duration_cast<std::chrono::milliseconds>(deadline - Clock::now()));
    }
    if (s.pending_writes >= kQueuedWrites) throw LinkError("board stopped accepting packets");
  }
  auto* buffer = static_cast<unsigned char*>(std::malloc(packet.size()));
  libusb_transfer* transfer = libusb_alloc_transfer(0);
  if (buffer == nullptr || transfer == nullptr) {
    std::free(buffer);
    if (transfer != nullptr) libusb_free_transfer(transfer);
    throw LinkError("allocate USB write");
  }
  std::memcpy(buffer, packet.data(), packet.size());
  libusb_fill_bulk_transfer(transfer, s.handle, s.out_endpoint, buffer, static_cast<int>(packet.size()),
                            onWrite, &s, 0);
  transfer->flags = LIBUSB_TRANSFER_FREE_BUFFER | LIBUSB_TRANSFER_FREE_TRANSFER;
  const int rc = libusb_submit_transfer(transfer);
  if (rc != 0) {
    libusb_free_transfer(transfer);
    throw LinkError(usbError("write to board", rc));
  }
  ++s.pending_writes;
}

void UsbLink::drain(std::chrono::milliseconds timeout)
{
  const auto deadline = Clock::now() + timeout;
  try {
    while (state_->pending_writes > 0 && Clock::now() < deadline) {
      handleEvents(std::chrono::duration_cast<std::chrono::milliseconds>(deadline - Clock::now()));
    }
  } catch (const LinkError&) {
    // Draining happens on the way out; a failed write has nowhere left to go.
  }
}
}  // namespace sentry_link
