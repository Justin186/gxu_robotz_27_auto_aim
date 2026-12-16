#ifndef AUTO_AIM__INFER__HALF_HPP
#define AUTO_AIM__INFER__HALF_HPP

#include <cstddef>
#include <cstdint>
#include <cstring>

namespace auto_aim
{

// IEEE 754 半精度 <-> 单精度。
// Jetson（aarch64）上直接用硬件类型，其它平台用手写位运算。
inline float fp16_to_fp32(uint16_t x)
{
#ifdef __aarch64__
  __fp16 h;
  std::memcpy(&h, &x, sizeof(h));
  return static_cast<float>(h);
#else
  const uint32_t sign = (static_cast<uint32_t>(x & 0x8000u)) << 16;
  uint32_t exp = (x >> 10) & 0x1fu;
  uint32_t mantissa = x & 0x03ffu;
  uint32_t bits;

  if (exp == 0) {
    if (mantissa == 0) {
      bits = sign;
    } else {
      exp = 1;
      while ((mantissa & 0x0400u) == 0) {
        mantissa <<= 1;
        --exp;
      }
      mantissa &= 0x03ffu;
      bits = sign | ((exp + 127 - 15) << 23) | (mantissa << 13);
    }
  } else if (exp == 31) {
    bits = sign | 0x7f800000u | (mantissa << 13);
  } else {
    bits = sign | ((exp + 127 - 15) << 23) | (mantissa << 13);
  }

  float out;
  std::memcpy(&out, &bits, sizeof(float));
  return out;
#endif
}

inline uint16_t fp32_to_fp16(float x)
{
#ifdef __aarch64__
  const __fp16 h = static_cast<__fp16>(x);
  uint16_t out;
  std::memcpy(&out, &h, sizeof(out));
  return out;
#else
  uint32_t bits;
  std::memcpy(&bits, &x, sizeof(float));
  const uint32_t sign = (bits >> 16) & 0x8000u;
  uint32_t mantissa = bits & 0x007fffffu;
  int32_t exp = static_cast<int32_t>((bits >> 23) & 0xffu) - 127 + 15;

  if (exp <= 0) {
    if (exp < -10) {
      return static_cast<uint16_t>(sign);
    }
    mantissa = (mantissa | 0x00800000u) >> (1 - exp);
    return static_cast<uint16_t>(sign | ((mantissa + 0x00001000u) >> 13));
  }
  if (exp >= 31) {
    return static_cast<uint16_t>(sign | 0x7c00u);
  }
  return static_cast<uint16_t>(
    sign | (static_cast<uint32_t>(exp) << 10) | ((mantissa + 0x00001000u) >> 13));
#endif
}

inline void fp16_to_fp32(const uint16_t * src, float * dst, size_t count)
{
#ifdef __aarch64__
  const auto * in = reinterpret_cast<const __fp16 *>(src);
  for (size_t i = 0; i < count; ++i) dst[i] = static_cast<float>(in[i]);
#else
  for (size_t i = 0; i < count; ++i) dst[i] = fp16_to_fp32(src[i]);
#endif
}

inline void fp32_to_fp16(const float * src, uint16_t * dst, size_t count)
{
#ifdef __aarch64__
  auto * out = reinterpret_cast<__fp16 *>(dst);
  for (size_t i = 0; i < count; ++i) out[i] = static_cast<__fp16>(src[i]);
#else
  for (size_t i = 0; i < count; ++i) dst[i] = fp32_to_fp16(src[i]);
#endif
}

}  // namespace auto_aim

#endif  // AUTO_AIM__INFER__HALF_HPP
