// -*- C++ -*-  Copyright (c) Microsoft Corporation; see LICENSE.
#ifndef MESH_PROCESSING_LIBHH_VECTOR4I_H_
#define MESH_PROCESSING_LIBHH_VECTOR4I_H_

#include "libHh/Vector4.h"

namespace hh {

namespace details {
// Signed int arithmetic that wraps around on overflow, like SSE and Neon, rather than having undefined behavior.
// (Since C++20, the conversion from unsigned to int is modular.)
[[nodiscard]] constexpr int add_wrap(int a, int b) { return int(unsigned(a) + unsigned(b)); }
[[nodiscard]] constexpr int sub_wrap(int a, int b) { return int(unsigned(a) - unsigned(b)); }
[[nodiscard]] constexpr int mul_wrap(int a, int b) { return int(unsigned(a) * unsigned(b)); }
}  // namespace details

// Abstraction of a 4-int vector, hopefully accelerated by vectorized CPU instructions, with the same backends as
// Vector4 (SSE2 plus optional SSE4.1, Neon, or scalar code).
// Each backend provides the same interface, which is split between the shared code and the "#if" sections:
//   Vector4i(), Vector4i(int), Vector4i(int x, int y, int z, int w), Vector4i(const Pixel&) (unnormalized),
//   Vector4i(const Vec4<int>&), size(), operator[], with(), begin(), end(), data(), ok(),
//   load_unaligned(), store_unaligned(), load_aligned(), store_aligned(), fill(), pixel() (clamped),
//   + - * / (each with a Vector4i or an int, also as compound assignments), unary -, int * Vector4i,
//   & | ^ (with a Vector4i), << >> (by an int; >> is arithmetic), min(), max(), dot(), abs(),
//   operator<<(std::ostream&).
// Operators + - * and dot() wrap around on overflow in all backends; / truncates toward zero.
class Vector4i {
  using type = Vector4i;

 public:
  Vector4i() = default;  // Uninitialized.
  explicit Vector4i(int j) { fill(j); }
  explicit Vector4i(const Vec4<int>& a) { load_unaligned(a.data()); }
  [[nodiscard]] size_t size() const noexcept { return 4; }
  [[HH_GNU_PURE]] [[nodiscard]] auto& operator[](this auto&& self, int i) { return HH_CHECK_BOUNDS(i, 4), self._c[i]; }
  [[nodiscard]] Vector4i with(int i, int j) const {
    HH_CHECK_BOUNDS(i, 4);
    Vector4i v = *this;
    v[i] = j;
    return v;
  }
  [[nodiscard]] friend Vector4i operator-(const Vector4i& l) { return Vector4i(0) - l; }
  // Integer division (truncating toward zero) is per element, as neither SSE nor Neon has a vector instruction.
  [[nodiscard]] friend Vector4i operator/(const Vector4i& l, const Vector4i& r) {
    return Vector4i(l[0] / r[0], l[1] / r[1], l[2] / r[2], l[3] / r[3]);
  }
  [[nodiscard]] friend Vector4i operator/(const Vector4i& v, int i) {
    return Vector4i(v[0] / i, v[1] / i, v[2] / i, v[3] / i);
  }
  [[nodiscard]] friend int dot(const Vector4i& l, const Vector4i& r) {
    const Vector4i v = l * r;
    using details::add_wrap;
    return add_wrap(add_wrap(v[0], v[1]), add_wrap(v[2], v[3]));
  }
  using value_type = int;
  using iterator = const int*;
  using const_iterator = const int*;
  [[nodiscard]] const int* begin() const { return _c; }
  [[nodiscard]] const int* end() const { return _c + 4; }
  [[nodiscard]] auto* data(this auto&& self) { return self._c; }
  friend std::ostream& operator<<(std::ostream& os, const Vector4i& v) {
    return os << "Vector4i(" << v[0] << ", " << v[1] << ", " << v[2] << ", " << v[3] << ")";
  }
  [[nodiscard]] static bool ok(int i) { return i >= 0 && i < 4; }

#if defined(HH_VECTOR4_SSE)
  Vector4i(int x, int y, int z, int w) { _r = _mm_set_epi32(w, z, y, x); }  // Note reverse ordering.
  explicit Vector4i(const Pixel& pixel) {
#if defined(HH_NO_SSE41)
    for_int(c, 4) _c[c] = pixel[c];
#else
    const __m128i in = _mm_cvtsi32_si128(std::bit_cast<int>(pixel));  // See to_Vector4_raw().
    _r = _mm_cvtepu8_epi32(in);  // Expand 4 unsigned 8-bit to 4 unsigned 32-bit (SSE4.1).
#endif
  }
  [[nodiscard]] Pixel pixel() const {
    const __m128i t2 = _mm_packs_epi32(_r, _r);   // 8 signed 32-bit -> 8 signed 16-bit (saturation).
    const __m128i t3 = _mm_packus_epi16(t2, t2);  // 16 signed 16-bit -> 16 unsigned 8-bit (saturation).
    return std::bit_cast<Pixel>(_mm_cvtsi128_si32(t3));
  }
  void load_unaligned(const int* src) { _r = _mm_loadu_si128(reinterpret_cast<const __m128i*>(src)); }
  void store_unaligned(int* dst) const { _mm_storeu_si128(reinterpret_cast<__m128i*>(dst), _r); }
  void load_aligned(const int* src) { _r = _mm_load_si128(reinterpret_cast<const __m128i*>(src)); }
  void store_aligned(int* dst) const { _mm_store_si128(reinterpret_cast<__m128i*>(dst), _r); }
  [[nodiscard]] friend Vector4i operator+(const Vector4i& l, const Vector4i& r) { return _mm_add_epi32(l._r, r._r); }
  [[nodiscard]] friend Vector4i operator-(const Vector4i& l, const Vector4i& r) { return _mm_sub_epi32(l._r, r._r); }
  [[nodiscard]] friend Vector4i operator*(const Vector4i& l, const Vector4i& r) {
#if defined(HH_NO_SSE41)
    using details::mul_wrap;
    return Vector4i(mul_wrap(l[0], r[0]), mul_wrap(l[1], r[1]), mul_wrap(l[2], r[2]), mul_wrap(l[3], r[3]));
#else
    return _mm_mullo_epi32(l._r, r._r);  // SSE4.1
#endif
  }
  [[nodiscard]] friend Vector4i operator+(const Vector4i& v, int i) { return _mm_add_epi32(v._r, _mm_set1_epi32(i)); }
  [[nodiscard]] friend Vector4i operator-(const Vector4i& v, int i) { return _mm_sub_epi32(v._r, _mm_set1_epi32(i)); }
  [[nodiscard]] friend Vector4i operator*(const Vector4i& v, int i) {
#if defined(HH_NO_SSE41)
    using details::mul_wrap;
    return Vector4i(mul_wrap(v[0], i), mul_wrap(v[1], i), mul_wrap(v[2], i), mul_wrap(v[3], i));
#else
    return _mm_mullo_epi32(v._r, _mm_set1_epi32(i));
#endif
  }
  void fill(int v) { _r = _mm_set1_epi32(v); }
#if defined(HH_NO_SSE41)
  [[nodiscard]] friend Vector4i min(const Vector4i& l, const Vector4i& r) {
    return Vector4i(min(l[0], r[0]), min(l[1], r[1]), min(l[2], r[2]), min(l[3], r[3]));
  }
  [[nodiscard]] friend Vector4i max(const Vector4i& l, const Vector4i& r) {
    return Vector4i(max(l[0], r[0]), max(l[1], r[1]), max(l[2], r[2]), max(l[3], r[3]));
  }
#else
  [[nodiscard]] friend Vector4i min(const Vector4i& l, const Vector4i& r) { return _mm_min_epi32(l._r, r._r); }
  [[nodiscard]] friend Vector4i max(const Vector4i& l, const Vector4i& r) { return _mm_max_epi32(l._r, r._r); }
#endif
  [[nodiscard]] friend Vector4i operator&(const Vector4i& l, const Vector4i& r) { return _mm_and_si128(l._r, r._r); }
  [[nodiscard]] friend Vector4i operator|(const Vector4i& l, const Vector4i& r) { return _mm_or_si128(l._r, r._r); }
  [[nodiscard]] friend Vector4i operator^(const Vector4i& l, const Vector4i& r) { return _mm_xor_si128(l._r, r._r); }
  [[nodiscard]] friend Vector4i operator<<(const Vector4i& l, int n) { return _mm_slli_epi32(l._r, n); }
  [[nodiscard]] friend Vector4i operator>>(const Vector4i& l, int n) { return _mm_srai_epi32(l._r, n); }
#if defined(HH_NO_SSE41)
  [[nodiscard]] friend Vector4i abs(const Vector4i& l) { return Vector4i(abs(l[0]), abs(l[1]), abs(l[2]), abs(l[3])); }
#else
  [[nodiscard]] friend Vector4i abs(const Vector4i& l) { return _mm_abs_epi32(l._r); }
#endif

 private:
  Vector4i(__m128i v) : _r(v) {}
  Vector4i& operator=(const __m128i& r) {
    _r = r;
    return *this;
  }
  union {
    __m128i _r;
    int _c[4];
  };

#elif defined(HH_VECTOR4_NEON)
  // These Neon intrinsics replaced per-element scalar code, but no benchmark has compared the two.
  Vector4i(int x, int y, int z, int w) {
    const int r[4] = {x, y, z, w};
    _r = vld1q_s32(r);
  }
  explicit Vector4i(const Pixel& pixel) {
    const uint8x8_t in = vcreate_u8(std::bit_cast<uint32_t>(pixel));
    // Expand 4 unsigned 8-bit to 4 unsigned 16-bit and then to 4 unsigned 32-bit.
    _r = vreinterpretq_s32_u32(vmovl_u16(vget_low_u16(vmovl_u8(in))));
  }
  [[nodiscard]] Pixel pixel() const {
    const uint16x4_t t1 = vqmovun_s32(_r);                  // 4 signed 32-bit -> 4 unsigned 16-bit (saturation).
    const uint8x8_t t2 = vqmovn_u16(vcombine_u16(t1, t1));  // 8 unsigned 16-bit -> 8 unsigned 8-bit (saturation).
    return std::bit_cast<Pixel>(vget_lane_u32(vreinterpret_u32_u8(t2), 0));
  }
  void load_unaligned(const int* src) { _r = vld1q_s32(src); }  // (vld1q_s32() requires no alignment.)
  void store_unaligned(int* dst) const { vst1q_s32(dst, _r); }
  void load_aligned(const int* src) { _r = vld1q_s32(src); }
  void store_aligned(int* dst) const { vst1q_s32(dst, _r); }
  [[nodiscard]] friend Vector4i operator+(const Vector4i& l, const Vector4i& r) { return vaddq_s32(l._r, r._r); }
  [[nodiscard]] friend Vector4i operator-(const Vector4i& l, const Vector4i& r) { return vsubq_s32(l._r, r._r); }
  [[nodiscard]] friend Vector4i operator*(const Vector4i& l, const Vector4i& r) { return vmulq_s32(l._r, r._r); }
  [[nodiscard]] friend Vector4i operator+(const Vector4i& v, int i) { return vaddq_s32(v._r, vdupq_n_s32(i)); }
  [[nodiscard]] friend Vector4i operator-(const Vector4i& v, int i) { return vsubq_s32(v._r, vdupq_n_s32(i)); }
  [[nodiscard]] friend Vector4i operator*(const Vector4i& v, int i) { return vmulq_n_s32(v._r, i); }
  void fill(int v) { _r = vdupq_n_s32(v); }
  [[nodiscard]] friend Vector4i min(const Vector4i& l, const Vector4i& r) { return vminq_s32(l._r, r._r); }
  [[nodiscard]] friend Vector4i max(const Vector4i& l, const Vector4i& r) { return vmaxq_s32(l._r, r._r); }
  [[nodiscard]] friend Vector4i operator&(const Vector4i& l, const Vector4i& r) { return vandq_s32(l._r, r._r); }
  [[nodiscard]] friend Vector4i operator|(const Vector4i& l, const Vector4i& r) { return vorrq_s32(l._r, r._r); }
  [[nodiscard]] friend Vector4i operator^(const Vector4i& l, const Vector4i& r) { return veorq_s32(l._r, r._r); }
  // (vshlq_n_s32() and vshrq_n_s32() require a constant shift; vshlq_s32() shifts right for a negative count.)
  [[nodiscard]] friend Vector4i operator<<(const Vector4i& l, int n) { return vshlq_s32(l._r, vdupq_n_s32(n)); }
  [[nodiscard]] friend Vector4i operator>>(const Vector4i& l, int n) { return vshlq_s32(l._r, vdupq_n_s32(-n)); }
  [[nodiscard]] friend Vector4i abs(const Vector4i& l) { return vabsq_s32(l._r); }

 private:
  Vector4i(int32x4_t v) : _r(v) {}
  Vector4i& operator=(const int32x4_t& r) {
    _r = r;
    return *this;
  }
  union {
    int32x4_t _r;
    int _c[4];
  };

#else   // Neither defined(HH_VECTOR4_SSE) nor defined(HH_VECTOR4_NEON).
  Vector4i(int x, int y, int z, int w) { _c[0] = x, _c[1] = y, _c[2] = z, _c[3] = w; }
  explicit Vector4i(const Pixel& pixel) { for_int(c, 4) _c[c] = pixel[c]; }
  [[nodiscard]] Pixel pixel() const {
    Pixel v;
    for_int(c, 4) v[c] = clamp_to_uint8(_c[c]);
    return v;
  }
  void load_unaligned(const int* src) { for_int(c, 4) _c[c] = src[c]; }
  void store_unaligned(int* dst) const { for_int(c, 4) dst[c] = _c[c]; }
  void load_aligned(const int* src) { for_int(c, 4) _c[c] = src[c]; }
  void store_aligned(int* dst) const { for_int(c, 4) dst[c] = _c[c]; }
  [[nodiscard]] friend Vector4i operator+(const Vector4i& l, const Vector4i& r) {
    using details::add_wrap;
    return Vector4i(add_wrap(l[0], r[0]), add_wrap(l[1], r[1]), add_wrap(l[2], r[2]), add_wrap(l[3], r[3]));
  }
  [[nodiscard]] friend Vector4i operator-(const Vector4i& l, const Vector4i& r) {
    using details::sub_wrap;
    return Vector4i(sub_wrap(l[0], r[0]), sub_wrap(l[1], r[1]), sub_wrap(l[2], r[2]), sub_wrap(l[3], r[3]));
  }
  [[nodiscard]] friend Vector4i operator*(const Vector4i& l, const Vector4i& r) {
    using details::mul_wrap;
    return Vector4i(mul_wrap(l[0], r[0]), mul_wrap(l[1], r[1]), mul_wrap(l[2], r[2]), mul_wrap(l[3], r[3]));
  }
  [[nodiscard]] friend Vector4i operator+(const Vector4i& v, int i) { return v + Vector4i(i); }
  [[nodiscard]] friend Vector4i operator-(const Vector4i& v, int i) { return v - Vector4i(i); }
  [[nodiscard]] friend Vector4i operator*(const Vector4i& v, int i) { return v * Vector4i(i); }
  void fill(int v) { for_int(c, 4) _c[c] = v; }
  [[nodiscard]] friend Vector4i min(const Vector4i& l, const Vector4i& r) {
    return Vector4i(min(l[0], r[0]), min(l[1], r[1]), min(l[2], r[2]), min(l[3], r[3]));
  }
  [[nodiscard]] friend Vector4i max(const Vector4i& l, const Vector4i& r) {
    return Vector4i(max(l[0], r[0]), max(l[1], r[1]), max(l[2], r[2]), max(l[3], r[3]));
  }
  [[nodiscard]] friend Vector4i operator&(const Vector4i& l, const Vector4i& r) {
    return Vector4i(l[0] & r[0], l[1] & r[1], l[2] & r[2], l[3] & r[3]);
  }
  [[nodiscard]] friend Vector4i operator|(const Vector4i& l, const Vector4i& r) {
    return Vector4i(l[0] | r[0], l[1] | r[1], l[2] | r[2], l[3] | r[3]);
  }
  [[nodiscard]] friend Vector4i operator^(const Vector4i& l, const Vector4i& r) {
    return Vector4i(l[0] ^ r[0], l[1] ^ r[1], l[2] ^ r[2], l[3] ^ r[3]);
  }
  [[nodiscard]] friend Vector4i operator<<(const Vector4i& l, int n) {
    return Vector4i(l[0] << n, l[1] << n, l[2] << n, l[3] << n);
  }
  [[nodiscard]] friend Vector4i operator>>(const Vector4i& l, int n) {
    return Vector4i(l[0] >> n, l[1] >> n, l[2] >> n, l[3] >> n);
  }
  [[nodiscard]] friend Vector4i abs(const Vector4i& l) { return Vector4i(abs(l[0]), abs(l[1]), abs(l[2]), abs(l[3])); }

 private:
  alignas(16)  // Since no __m128i element to induce 16-byte alignment.
      int _c[4];
#endif  // defined(HH_VECTOR4_SSE) or defined(HH_VECTOR4_NEON)
};

Vector4i operator+(const Vector4i& l, const Vector4i& r);
Vector4i operator-(const Vector4i& l, const Vector4i& r);
Vector4i operator*(const Vector4i& l, const Vector4i& r);
Vector4i operator+(const Vector4i& v, int i);
Vector4i operator-(const Vector4i& v, int i);
Vector4i operator*(const Vector4i& v, int i);
Vector4i operator/(const Vector4i& l, const Vector4i& r);
Vector4i operator/(const Vector4i& v, int i);
int dot(const Vector4i& l, const Vector4i& r);
Vector4i operator&(const Vector4i& l, const Vector4i& r);
Vector4i operator|(const Vector4i& l, const Vector4i& r);
Vector4i operator^(const Vector4i& l, const Vector4i& r);
Vector4i operator<<(const Vector4i& l, int n);
Vector4i operator>>(const Vector4i& l, int n);

[[nodiscard]] inline Vector4i operator*(int i, const Vector4i& v) { return v * i; }
inline Vector4i& operator+=(Vector4i& l, const Vector4i& r) { return l = l + r; }
inline Vector4i& operator-=(Vector4i& l, const Vector4i& r) { return l = l - r; }
inline Vector4i& operator*=(Vector4i& l, const Vector4i& r) { return l = l * r; }
inline Vector4i& operator/=(Vector4i& l, const Vector4i& r) { return l = l / r; }
inline Vector4i& operator+=(Vector4i& l, int i) { return l = l + i; }
inline Vector4i& operator-=(Vector4i& l, int i) { return l = l - i; }
inline Vector4i& operator*=(Vector4i& l, int i) { return l = l * i; }
inline Vector4i& operator/=(Vector4i& l, int i) { return l = l / i; }

// See Vector4.
static_assert(std::is_trivially_default_constructible_v<Vector4i>);
static_assert(std::is_trivially_copyable_v<Vector4i>);

}  // namespace hh

#endif  // MESH_PROCESSING_LIBHH_VECTOR4I_H_
