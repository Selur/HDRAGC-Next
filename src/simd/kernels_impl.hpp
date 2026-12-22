// SPDX-License-Identifier: GPL-3.0-only
// The kernels of kernels.hpp, included by one source file per instruction set. Everything here has internal linkage
// (anonymous namespace): code compiled for a wider instruction set must never be merged with the code of another
// tier by the linker, so no std:: templates either. Loops are written for the vectoriser; the order of the
// operations is fixed and the same for border and interior pixels, so all tiers give the same bits.
#pragma once

#include <math.h>

#include "simd/kernels.hpp"

namespace hdragc {
namespace {

#if defined(_MSC_VER) && !defined(__clang__)
#define HDRAGC_RESTRICT __restrict
#else
#define HDRAGC_RESTRICT __restrict__
#endif

inline int iclamp(int v, int n) { return v < 0 ? 0 : (v >= n ? n - 1 : v); }
inline float magnitude(float v) { return v < 0.0f ? -v : v; }

// Rounds half to even and clamps to 0..peak. Rounding by the precision limit of double is made of plain operations,
// so it vectorises in every tier. The clamp comes first: the bounds are integers, so the result is the same.
inline int roundClamp(double v, double peak) {
  constexpr double big = 4503599627370496.0;  // 2^52
  v = v > 0.0 ? v : 0.0;
  v = v < peak ? v : peak;
  return int((v + big) - big);
}

template <typename T>
void load(const T* HDRAGC_RESTRICT s, float* HDRAGC_RESTRICT d, int n, float peak) {
  for (int x = 0; x < n; x++) d[x] = float(s[x]) / peak;
}

inline float taps(float a, float b, float c, float d, float e) {
  return ((((a + 4.0f * b) + 6.0f * c) + 4.0f * d) + e) * 0.0625f;
}

void downRow(const float* HDRAGC_RESTRICT s, int sw, float* HDRAGC_RESTRICT d, int dw) {
  auto border = [&](int x) {
    d[x] = taps(s[iclamp(2 * x - 2, sw)], s[iclamp(2 * x - 1, sw)], s[iclamp(2 * x, sw)], s[iclamp(2 * x + 1, sw)],
                s[iclamp(2 * x + 2, sw)]);
  };
  border(0);
  const int end = dw - 1;
  for (int x = 1; x < end; x++) d[x] = taps(s[2 * x - 2], s[2 * x - 1], s[2 * x], s[2 * x + 1], s[2 * x + 2]);
  if (dw > 1) border(dw - 1);
}

void downColumn(const float* const rows[5], float* HDRAGC_RESTRICT d, int n) {
  // The row pointers may be equal (clamped borders); they are only read.
  const float *a = rows[0], *b = rows[1], *c = rows[2], *e = rows[3], *f = rows[4];
  for (int x = 0; x < n; x++) d[x] = taps(a[x], b[x], c[x], e[x], f[x]);
}

void upRow(const float* HDRAGC_RESTRICT s, int sw, float* HDRAGC_RESTRICT d, int dw) {
  // Even pixels lie 3/4 of the way from s[k-1] to s[k], odd ones 1/4 from s[k] to s[k+1].
  auto border = [&](int x) {
    const int k = x >> 1;
    const float a = s[iclamp((x & 1) ? k : k - 1, sw)], b = s[iclamp((x & 1) ? k + 1 : k, sw)];
    d[x] = a + ((x & 1) ? 0.25f : 0.75f) * (b - a);
  };
  const int pairs = (dw >> 1) < sw - 1 ? (dw >> 1) : sw - 1;  // the pairs 1 .. pairs-1 need no clamping
  for (int x = 0; x < 2 && x < dw; x++) border(x);
  for (int k = 1; k < pairs; k++) {
    const float a = s[k - 1], b = s[k], c = s[k + 1];
    d[2 * k] = a + 0.75f * (b - a);
    d[2 * k + 1] = b + 0.25f * (c - b);
  }
  for (int x = pairs > 1 ? 2 * pairs : 2; x < dw; x++) border(x);
}

void blendRows(const float* HDRAGC_RESTRICT a, const float* HDRAGC_RESTRICT b, float f, float* HDRAGC_RESTRICT d,
               int n) {
  const float g = 1.0f - f;
  for (int x = 0; x < n; x++) d[x] = a[x] * g + b[x] * f;
}

void reconstruct(const float* HDRAGC_RESTRICT oa, const float* HDRAGC_RESTRICT ob, const float* HDRAGC_RESTRICT na,
                 const float* HDRAGC_RESTRICT nb, float f, const float* HDRAGC_RESTRICT level,
                 float* HDRAGC_RESTRICT d, int n) {
  const float g = 1.0f - f;
  for (int x = 0; x < n; x++) {
    const float detail = level[x] - (oa[x] * g + ob[x] * f);
    const float b = na[x] * g + nb[x] * f;
    const float weak = 1.0f - 0.7f * magnitude(2.0f * b - 1.0f);
    const float w = magnitude(detail) > 0.10f ? weak : 1.0f;
    d[x] = b + detail * w;
  }
}

double sumRow(const float* HDRAGC_RESTRICT s, int n) {
  float p[8] = {0, 0, 0, 0, 0, 0, 0, 0};
  int x = 0;
  for (; x + 8 <= n; x += 8)
    for (int i = 0; i < 8; i++) p[i] += s[x + i];
  double sum = 0.0;
  for (int i = 0; i < 8; i++) sum += double(p[i]);
  for (; x < n; x++) sum += double(s[x]);
  return sum;
}

template <typename T>
void store(const float* HDRAGC_RESTRICT s, T* HDRAGC_RESTRICT d, int n, double peak,
           const float* HDRAGC_RESTRICT dither) {
  for (int x0 = 0; x0 < n; x0 += kDitherSize) {
    const int m = n - x0 < kDitherSize ? n - x0 : kDitherSize;
    const float* HDRAGC_RESTRICT sp = s + x0;
    T* HDRAGC_RESTRICT dp = d + x0;
    for (int x = 0; x < m; x++) dp[x] = T(roundClamp(double(sp[x]) * peak + double(dither[x]), peak));
  }
}

template <typename T>
void roundRow(const double* HDRAGC_RESTRICT s, T* HDRAGC_RESTRICT d, int n, double peak,
              const float* HDRAGC_RESTRICT dither) {
  for (int x0 = 0; x0 < n; x0 += kDitherSize) {
    const int m = n - x0 < kDitherSize ? n - x0 : kDitherSize;
    const double* HDRAGC_RESTRICT sp = s + x0;
    T* HDRAGC_RESTRICT dp = d + x0;
    for (int x = 0; x < m; x++) dp[x] = T(roundClamp(sp[x] + double(dither[x]), peak));
  }
}

void limitLift(const float* HDRAGC_RESTRICT original, float* HDRAGC_RESTRICT s, int n, float cap) {
  for (int x = 0; x < n; x++) {
    const float o = original[x], v = s[x];
    s[x] = v - o > cap ? o + cap : v;
  }
}

template <bool LumaRatio>
void chromaRow(const ChromaArgs& a, const float* HDRAGC_RESTRICT u, const float* HDRAGC_RESTRICT v,
               const float* HDRAGC_RESTRICT ratio, const float* HDRAGC_RESTRICT luma, double* HDRAGC_RESTRICT du,
               double* HDRAGC_RESTRICT dv, int n) {
  const float neutral = a.neutral, inMax = a.inMax, cu = float(a.castU), cv = float(a.castV);
  const float saturation = a.saturation, mix = a.mix, keep = 1.0f - a.mix, softknee = a.softknee;
  const double outNeutral = a.outNeutral, outMax = a.outMax, castU = a.castU, castV = a.castV;
  for (int x = 0; x < n; x++) {
    const float pu = (u[x] - neutral) / inMax - cu;
    const float pv = (v[x] - neutral) / inMax - cv;
    const float m = sqrtf(pu * pu + pv * pv);
    float r;
    if (LumaRatio) {
      // Gain, then a soft limit that falls towards black and white. Divisions by zero only reach discarded values.
      const float s = m * (saturation * (keep + mix * ratio[x]));
      const float y = luma[x], z = 1.0f - y;
      float limit = 1.2f * (y < z ? y : z);
      limit = limit < 0.05f ? 0.05f : limit;
      const float knee = softknee * limit;
      const float excess = s - knee, room = limit - knee;
      const float soft = knee + excess * room / (excess + room);
      float t = s > knee ? soft : s;
      t = t > limit ? limit : t;
      r = s > 1e-6f ? t : s;
    } else {
      const float s = m * saturation;
      r = s > 0.5f ? 0.5f : s;
    }
    const float quotient = r / m;
    const float scale = m > 1e-6f ? quotient : 0.0f;
    du[x] = outNeutral + (castU + double(pu * scale)) * outMax;
    dv[x] = outNeutral + (castV + double(pv * scale)) * outMax;
  }
}

void chroma(const ChromaArgs& a, const float* u, const float* v, const float* ratio, const float* luma, double* du,
            double* dv, int n) {
  if (ratio) {
    chromaRow<true>(a, u, v, ratio, luma, du, dv, n);
  } else {
    chromaRow<false>(a, u, v, nullptr, nullptr, du, dv, n);
  }
}

template <typename T>
uint64_t sumCodes(const T* s, int n) {
  uint64_t sum = 0;
  for (int x0 = 0; x0 < n; x0 += 4096) {  // 4096 * 65535 fits into 32 bits
    const int m = n - x0 < 4096 ? n - x0 : 4096;
    uint32_t part = 0;
    for (int x = 0; x < m; x++) part += s[x0 + x];
    sum += part;
  }
  return sum;
}

const KernelTable& table() {
  static constexpr KernelTable t = {  // constant data: no code of this tier runs before the CPU check
      load<uint8_t>,      load<uint16_t>,    downRow,         downColumn,      upRow,     blendRows,
      reconstruct,        sumRow,            store<uint8_t>,  store<uint16_t>, limitLift, chroma,
      roundRow<uint8_t>,  roundRow<uint16_t>, sumCodes<uint8_t>, sumCodes<uint16_t>,
  };
  return t;
}

}  // namespace
}  // namespace hdragc
