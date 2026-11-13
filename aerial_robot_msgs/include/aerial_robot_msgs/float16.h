#ifndef AERIAL_ROBOT_MSGS_FLOAT16_H
#define AERIAL_ROBOT_MSGS_FLOAT16_H

#include <cstdint>
#include <cstring>
#include <limits>

namespace aerial_robot_msgs
{

static_assert(sizeof(float) == sizeof(uint32_t) && std::numeric_limits<float>::is_iec559 &&
              std::numeric_limits<float>::digits == 24, "IEEE 754 binary32 float is required");

// Keep this codec identical to spinal's util/float16.h for wire compatibility.
// Store IEEE 754 binary16 bits in int16_t, rounding to nearest, ties to even.
inline int16_t Float32ToFloat16(float value)
{
  uint32_t bits;
  std::memcpy(&bits, &value, sizeof(bits));
  const uint16_t sign = (bits >> 16) & 0x8000u;
  const uint32_t exponent = (bits >> 23) & 0xffu;
  const uint32_t fraction = bits & 0x7fffffu;
  uint32_t magnitude = 0;

  if (exponent == 255)
    magnitude = fraction == 0 ? 0x7c00u : 0x7e00u;
  else if (exponent > 142)
    magnitude = 0x7c00u;
  else if (exponent >= 102)
    {
      const bool subnormal = exponent <= 112;
      const uint32_t significand = subnormal ? fraction | 0x800000u : fraction;
      const uint32_t shift = subnormal ? 126 - exponent : 13;
      magnitude = subnormal ? significand >> shift :
        ((exponent - 112) << 10) | (significand >> shift);
      const uint32_t remainder = significand & ((uint32_t(1) << shift) - 1);
      const uint32_t halfway = uint32_t(1) << (shift - 1);
      if (remainder > halfway || (remainder == halfway && (magnitude & 1u)))
        ++magnitude;
    }

  const uint16_t encoded = sign | static_cast<uint16_t>(magnitude);
  int16_t result;
  std::memcpy(&result, &encoded, sizeof(result));
  return result;
}

inline float float16ToFloat32(int16_t value)
{
  uint16_t encoded;
  std::memcpy(&encoded, &value, sizeof(encoded));
  const uint32_t sign = uint32_t(encoded & 0x8000u) << 16;
  const uint32_t exponent = (encoded >> 10) & 0x1fu;
  uint32_t fraction = encoded & 0x3ffu;
  uint32_t bits = sign;

  if (exponent == 0)
    {
      if (fraction != 0)
        {
          int normalized_exponent = -14;
          while ((fraction & 0x400u) == 0)
            {
              fraction <<= 1;
              --normalized_exponent;
            }
          bits |= uint32_t(normalized_exponent + 127) << 23;
          bits |= (fraction & 0x3ffu) << 13;
        }
    }
  else
    {
      bits |= (exponent == 31 ? 255u : exponent + 112) << 23;
      bits |= fraction << 13;
    }

  float result;
  std::memcpy(&result, &bits, sizeof(result));
  return result;
}

}  // namespace aerial_robot_msgs

#endif
