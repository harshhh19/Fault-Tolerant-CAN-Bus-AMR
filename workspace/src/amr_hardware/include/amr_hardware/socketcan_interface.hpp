#pragma once

#include <linux/can.h>
#include <cstdint>
#include <string>

namespace amr_hardware
{

class SocketCanInterface
{
public:
  SocketCanInterface() = default;
  ~SocketCanInterface();

  SocketCanInterface(const SocketCanInterface &) = delete;
  SocketCanInterface & operator=(const SocketCanInterface &) = delete;

  bool open(const std::string & interface_name, std::string & error_out);
  void close();
  bool is_open() const { return fd_ >= 0; }

  bool send_frame(uint32_t can_id, const uint8_t data[8], uint8_t dlc = 8);
  // Non-blocking read: returns 1 if a frame was read, 0 if no frame available, -1 on error.
  int read_frame(struct can_frame & frame_out);

private:
  int fd_{-1};
  std::string ifname_;
};

}  // namespace amr_hardware
