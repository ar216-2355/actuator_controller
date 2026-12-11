// Framing of the G474 RoboMaster controller USB protocol v3 (rbm_protocol.h):
//   A5 5A | type u8 | len u16 | payload[len] | crc u16   (little endian, CRC-16/CCITT-FALSE over type, len, payload)
#pragma once

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <type_traits>
#include <vector>

#include "actuator_controller/rbm_protocol.h"

namespace actuator_controller
{

// the payload structs must have the sizes the controller uses
static_assert(sizeof(rbm_hello_t) == 4, "rbm_hello_t");
static_assert(sizeof(rbm_joint_config_t) == 44, "rbm_joint_config_t (the header comment says 48)");
static_assert(sizeof(rbm_joint_gains_t) == 40, "rbm_joint_gains_t");
static_assert(sizeof(rbm_stream_item_t) == 8, "rbm_stream_item_t");
static_assert(sizeof(rbm_traj_hdr_t) == 8, "rbm_traj_hdr_t");
static_assert(sizeof(rbm_can_send_t) == 16, "rbm_can_send_t");
static_assert(sizeof(rbm_state_hdr_t) == 16, "rbm_state_hdr_t");
static_assert(sizeof(rbm_joint_state_t) == 36, "rbm_joint_state_t");
static_assert(sizeof(rbm_traj_status_t) == 16, "rbm_traj_status_t");
static_assert(sizeof(rbm_can_frame_t) == 20, "rbm_can_frame_t");
static_assert(sizeof(rbm_nack_t) == 4, "rbm_nack_t");

// append the raw bytes of a packed struct (or scalar) to a payload
template<class T>
inline void append(std::vector<uint8_t> & out, const T & v)
{
  static_assert(std::is_trivially_copyable<T>::value, "POD only");
  const auto * p = reinterpret_cast<const uint8_t *>(&v);
  out.insert(out.end(), p, p + sizeof(T));
}

// one complete frame; payload length must be <= RBM_MAX_PAYLOAD
inline std::vector<uint8_t> encode_frame(uint8_t type, const uint8_t * payload, size_t len)
{
  std::vector<uint8_t> f;
  f.reserve(len + RBM_OVERHEAD);
  f.push_back(RBM_SOF0);
  f.push_back(RBM_SOF1);
  f.push_back(type);
  f.push_back(static_cast<uint8_t>(len & 0xFF));
  f.push_back(static_cast<uint8_t>((len >> 8) & 0xFF));
  if (len) {f.insert(f.end(), payload, payload + len);}
  uint16_t crc = rbm_crc16(0xFFFF, f.data() + 2, static_cast<uint32_t>(3 + len));
  f.push_back(static_cast<uint8_t>(crc & 0xFF));
  f.push_back(static_cast<uint8_t>(crc >> 8));
  return f;
}

inline std::vector<uint8_t> encode_frame(uint8_t type, const std::vector<uint8_t> & payload)
{
  return encode_frame(type, payload.data(), payload.size());
}

// Stream decoder: finds A5 5A, checks the length and the CRC. A frame with a bad CRC is skipped one byte at a
// time so that a real frame hidden inside it is still found.
class FrameDecoder
{
public:
  struct Stats
  {
    uint64_t frames = 0;
    uint64_t crc_errors = 0;
    uint64_t len_errors = 0;
  };

  // cb(uint8_t type, const uint8_t * payload, uint16_t len) for every valid frame
  template<class Callback>
  void feed(const uint8_t * data, size_t n, Callback && cb)
  {
    buf_.insert(buf_.end(), data, data + n);
    size_t i = 0;
    while (true) {
      while (i + 1 < buf_.size() && !(buf_[i] == RBM_SOF0 && buf_[i + 1] == RBM_SOF1)) {i++;}
      if (buf_.size() - i < RBM_HEADER_SIZE) {break;}
      uint16_t len = static_cast<uint16_t>(buf_[i + 3] | (buf_[i + 4] << 8));
      if (len > RBM_MAX_PAYLOAD) {stats_.len_errors++; i++; continue;}
      if (buf_.size() - i < static_cast<size_t>(len) + RBM_OVERHEAD) {break;}
      const uint8_t * f = buf_.data() + i;
      uint16_t crc = static_cast<uint16_t>(f[5 + len] | (f[6 + len] << 8));
      if (rbm_crc16(0xFFFF, f + 2, 3u + len) != crc) {stats_.crc_errors++; i++; continue;}
      stats_.frames++;
      cb(f[2], f + 5, len);
      i += len + RBM_OVERHEAD;
    }
    buf_.erase(buf_.begin(), buf_.begin() + static_cast<std::ptrdiff_t>(i));
  }

  void reset() {buf_.clear();}
  const Stats & stats() const {return stats_;}

private:
  std::vector<uint8_t> buf_;
  Stats stats_;
};

}  // namespace actuator_controller
