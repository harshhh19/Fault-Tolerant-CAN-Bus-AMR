#include "amr_hardware/socketcan_interface.hpp"

#include <fcntl.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>

namespace amr_hardware
{

SocketCanInterface::~SocketCanInterface()
{
  close();
}

bool SocketCanInterface::open(const std::string & interface_name, std::string & error_out)
{
  close();
  ifname_ = interface_name;

  int sock = ::socket(PF_CAN, SOCK_RAW, CAN_RAW);
  if (sock < 0) {
    error_out = "socket(PF_CAN) failed: " + std::string(std::strerror(errno));
    return false;
  }

  struct ifreq ifr {};
  if (interface_name.size() >= IFNAMSIZ) {
    ::close(sock);
    error_out = "CAN interface name too long: " + interface_name;
    return false;
  }
  std::strncpy(ifr.ifr_name, interface_name.c_str(), IFNAMSIZ - 1);

  if (::ioctl(sock, SIOCGIFINDEX, &ifr) < 0) {
    ::close(sock);
    error_out = "ioctl(SIOCGIFINDEX) failed for '" + interface_name + "': " +
      std::string(std::strerror(errno));
    return false;
  }

  struct sockaddr_can addr {};
  addr.can_family = AF_CAN;
  addr.can_ifindex = ifr.ifr_ifindex;

  if (::bind(sock, reinterpret_cast<struct sockaddr *>(&addr), sizeof(addr)) < 0) {
    ::close(sock);
    error_out = "bind(AF_CAN) failed for '" + interface_name + "': " +
      std::string(std::strerror(errno));
    return false;
  }

  // Set non-blocking mode for deterministic control loop reads
  int flags = ::fcntl(sock, F_GETFL, 0);
  if (flags >= 0) {
    ::fcntl(sock, F_SETFL, flags | O_NONBLOCK);
  }

  fd_ = sock;
  return true;
}

void SocketCanInterface::close()
{
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
}

bool SocketCanInterface::send_frame(uint32_t can_id, const uint8_t data[8], uint8_t dlc)
{
  if (fd_ < 0) {
    return false;
  }
  struct can_frame frame {};
  frame.can_id = can_id & CAN_SFF_MASK;
  frame.can_dlc = dlc > 8 ? 8 : dlc;
  std::memcpy(frame.data, data, frame.can_dlc);

  ssize_t nbytes = ::write(fd_, &frame, sizeof(struct can_frame));
  return nbytes == static_cast<ssize_t>(sizeof(struct can_frame));
}

int SocketCanInterface::read_frame(struct can_frame & frame_out)
{
  if (fd_ < 0) {
    return -1;
  }
  ssize_t nbytes = ::read(fd_, &frame_out, sizeof(struct can_frame));
  if (nbytes < 0) {
    if (errno == EAGAIN || errno == EWOULDBLOCK) {
      return 0;
    }
    return -1;
  }
  if (nbytes < static_cast<ssize_t>(sizeof(struct can_frame))) {
    return 0;
  }
  return 1;
}

}  // namespace amr_hardware
