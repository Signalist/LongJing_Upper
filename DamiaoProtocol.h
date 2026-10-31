#pragma once
#include <stdint.h>
#include <math.h>

// DM4310 wire ranges, identical to cool_robot_arm/devices/DM_CAN.py.
namespace UpperMit {
inline float halfLe(const uint8_t* bytes) {
  const uint16_t bits = uint16_t(bytes[0]) | (uint16_t(bytes[1]) << 8);
  const unsigned exponent = (bits >> 10) & 31;
  const unsigned mantissa = bits & 1023;
  float value = exponent == 31 ? (mantissa ? NAN : INFINITY) :
      (exponent == 0 ? ldexpf(float(mantissa), -24) :
                       ldexpf(float(1024 + mantissa), int(exponent) - 25));
  return bits & 0x8000 ? -value : value;
}
constexpr float PMax = 12.5f, VMax = 30.0f, TMax = 10.0f;
constexpr uint32_t ParameterId = 0x7ff;
enum Special : uint8_t { Damping = 0xf8, Home = 0xf9, ClearFault = 0xfb, Enable = 0xfc, Disable = 0xfd, Zero = 0xfe };
enum Operation : uint8_t { Read = 0x33, Write = 0x55, Save = 0xaa, Refresh = 0xcc };
inline uint16_t encodeCurrent(float amps) {
  if (!isfinite(amps)) return 0x8000;
  float scaled = amps * 10000.0f; // 0.1 mA per count.
  scaled = fmaxf(-32767.0f, fminf(32767.0f, scaled));
  return uint16_t(int16_t(roundf(scaled)));
}
struct Command { float p, v, kp, kd, torque; };
inline float decode(uint32_t value, float low, float high, unsigned bits) {
  return float(value) / float((1UL << bits) - 1) * (high - low) + low;
}
inline uint32_t encode(float value, float low, float high, unsigned bits) {
  if (!isfinite(value)) value = 0;
  if (value < low) value = low;
  if (value > high) value = high;
  return uint32_t((value - low) / (high - low) * float((1UL << bits) - 1));
}
// Signed zero lies between the two central codes. Neutralize those command
// codes only; feedback keeps the standard linear DM4310 quantization.
inline float signedCommand(uint32_t value, float maximum, unsigned bits) {
  uint32_t middle = 1UL << (bits - 1);
  if (value == middle - 1 || value == middle) return 0.0f;
  return decode(value, -maximum, maximum, bits);
}
inline Command unpack(const uint8_t* d, float pMax = PMax, float vMax = VMax, float tMax = TMax) {
  return {signedCommand((uint32_t(d[0]) << 8) | d[1], pMax, 16),
          signedCommand((uint32_t(d[2]) << 4) | (d[3] >> 4), vMax, 12),
          decode((uint32_t(d[3] & 15) << 8) | d[4], 0, 500, 12),
          decode((uint32_t(d[5]) << 4) | (d[6] >> 4), 0, 5, 12),
          signedCommand((uint32_t(d[6] & 15) << 8) | d[7], tMax, 12)};
}
inline void feedback(uint8_t* d, uint8_t slave, bool enabled, float p, float v, float t, float pMax = PMax, float vMax = VMax, float tMax = TMax) {
  uint32_t pu = encode(p, -pMax, pMax, 16), vu = encode(v, -vMax, vMax, 12),
           tu = encode(t, -tMax, tMax, 12);
  d[0] = (enabled ? 0x10 : 0) | (slave & 15);
  d[1] = pu >> 8; d[2] = pu;
  d[3] = vu >> 4; d[4] = ((vu & 15) << 4) | (tu >> 8); d[5] = tu;
  d[6] = d[7] = 0; // No MOS/motor temperature sensors on Upper.
}
inline int special(const uint8_t* d) {
  for (unsigned i = 0; i < 7; ++i) if (d[i] != 0xff) return -1;
  return d[7];
}
inline float current(const Command& c, float p, float v, float kt, float limit) {
  if (!(kt > 0) || !isfinite(kt) || !(limit >= 0) || !isfinite(limit) ||
      !isfinite(p) || !isfinite(v) || !isfinite(c.p) || !isfinite(c.v) ||
      !isfinite(c.kp) || !isfinite(c.kd) || !isfinite(c.torque)) return 0;
  float iq = (c.kp * (c.p - p) + c.kd * (c.v - v) + c.torque) / kt;
  return fmaxf(-limit, fminf(limit, iq));
}
}
