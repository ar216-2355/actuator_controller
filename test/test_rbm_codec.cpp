#include <gtest/gtest.h>

#include <vector>

#include "actuator_controller/rbm_codec.hpp"

namespace rc = actuator_controller;

struct Rx
{
  uint8_t type;
  std::vector<uint8_t> payload;
};

static std::vector<Rx> decode(
  rc::FrameDecoder & d, const std::vector<uint8_t> & bytes,
  size_t chunk = 1)
{
  std::vector<Rx> out;
  for (size_t i = 0; i < bytes.size(); i += chunk) {
    size_t n = std::min(chunk, bytes.size() - i);
    d.feed(
      bytes.data() + i, n, [&](uint8_t t, const uint8_t * p, uint16_t len) {
        out.push_back({t, std::vector<uint8_t>(p, p + len)});
      });
  }
  return out;
}

TEST(RbmCodec, Crc16CcittFalse)
{
  const uint8_t s[] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
  EXPECT_EQ(rbm_crc16(0xFFFF, s, 9), 0x29B1);
}

TEST(RbmCodec, HelloFrameLayout)
{
  std::vector<uint8_t> p;
  rc::append(p, rbm_hello_t{RBM_HOST_PC, RBM_VERSION, 0});
  auto f = rc::encode_frame(RBM_HELLO, p);
  ASSERT_EQ(f.size(), 4u + RBM_OVERHEAD);
  EXPECT_EQ(f[0], 0xA5);
  EXPECT_EQ(f[1], 0x5A);
  EXPECT_EQ(f[2], RBM_HELLO);
  EXPECT_EQ(f[3], 4);
  EXPECT_EQ(f[4], 0);
  EXPECT_EQ(f[5], RBM_HOST_PC);
  uint16_t crc = rbm_crc16(0xFFFF, f.data() + 2, 3 + 4);
  EXPECT_EQ(f[9], crc & 0xFF);
  EXPECT_EQ(f[10], crc >> 8);
}

TEST(RbmCodec, RoundTripWithNoiseAndBadCrc)
{
  std::vector<uint8_t> payload(600);
  for (size_t i = 0; i < payload.size(); i++) {
    payload[i] = static_cast<uint8_t>(i * 7);
                                                                                        }
  auto a = rc::encode_frame(RBM_STATE, payload);
  auto b = rc::encode_frame(RBM_NACK, std::vector<uint8_t>{1, 2, 3, 4});
  auto bad = b;
  bad[6] ^= 0xFF;

  std::vector<uint8_t> stream = {0x00, 0xA5, 0x13, 0xA5};
  stream.insert(stream.end(), a.begin(), a.end());
  stream.insert(stream.end(), bad.begin(), bad.end());
  stream.insert(stream.end(), b.begin(), b.end());

  for (size_t chunk : {1u, 7u, 4096u}) {
    rc::FrameDecoder d;
    auto rx = decode(d, stream, chunk);
    ASSERT_EQ(rx.size(), 2u) << "chunk " << chunk;
    EXPECT_EQ(rx[0].type, RBM_STATE);
    EXPECT_EQ(rx[0].payload, payload);
    EXPECT_EQ(rx[1].type, RBM_NACK);
    EXPECT_EQ(rx[1].payload, (std::vector<uint8_t>{1, 2, 3, 4}));
    EXPECT_EQ(d.stats().crc_errors, 1u);
  }
}

TEST(RbmCodec, TrajectoryPayloadSize)
{
  // 16 joints: 8 header + 16 joints + 5 points * 196
  EXPECT_EQ(RBM_TRAJ_POINT_SIZE(16), 196u);
  EXPECT_LE(RBM_TRAJ_PAYLOAD_SIZE(16, 5), static_cast<uint32_t>(RBM_MAX_PAYLOAD));
  EXPECT_GT(RBM_TRAJ_PAYLOAD_SIZE(16, 6), static_cast<uint32_t>(RBM_MAX_PAYLOAD));
}
