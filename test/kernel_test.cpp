// SPDX-License-Identifier: GPL-3.0-only
// Every kernel tier this CPU runs against the C kernels on random data: the results must be identical bit for bit.
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <random>
#include <vector>

#include "simd/kernels.hpp"

using namespace hdragc;

namespace {

std::mt19937 rng(12345);
int failures = 0;

std::vector<float> random(int n, float lo, float hi) {
  std::uniform_real_distribution<float> d(lo, hi);
  std::vector<float> v(static_cast<size_t>(n));
  for (float& x : v) x = d(rng);
  return v;
}

// Runs f with both tables and compares the outputs of n values of T.
template <typename T, typename F>
void compare(const char* tier, const char* name, const KernelTable& t, const KernelTable& c, int n, F&& f) {
  std::vector<T> a(size_t(n), T(1)), b(size_t(n), T(1));
  f(t, a.data());
  f(c, b.data());
  if (std::memcmp(a.data(), b.data(), size_t(n) * sizeof(T)) != 0) {
    std::printf("FAIL %s %s, %d values\n", tier, name, n);
    failures++;
  }
}

void testTier(const char* tier, const KernelTable& t, const KernelTable& c) {
  for (int n : {1, 2, 3, 7, 17, 33, 64, 101, 720, 1923}) {
    std::vector<uint8_t> b8(static_cast<size_t>(n));
    std::vector<uint16_t> b16(static_cast<size_t>(n));
    for (uint8_t& v : b8) v = uint8_t(rng());
    for (uint16_t& v : b16) v = uint16_t(rng());
    const std::vector<float> p = random(n, 0, 1), q = random(n, 0, 1), r = random(n, 0, 1), s = random(n, 0, 1);
    const std::vector<float> wide = random(n, -0.2f, 1.2f), dither = random(kDitherSize, -0.5f, 0.5f);

    compare<float>(tier, "load8", t, c, n, [&](auto& k, float* d) { k.load8(b8.data(), d, n, 255.0f); });
    compare<float>(tier, "load16", t, c, n, [&](auto& k, float* d) { k.load16(b16.data(), d, n, 65535.0f); });
    const int half = n / 2 > 0 ? n / 2 : 1;
    compare<float>(tier, "downRow", t, c, half, [&](auto& k, float* d) { k.downRow(p.data(), n, d, half); });
    const float* rows[5] = {p.data(), q.data(), r.data(), s.data(), s.data()};
    compare<float>(tier, "downColumn", t, c, n, [&](auto& k, float* d) { k.downColumn(rows, d, n); });
    for (int dw : {2 * n, 2 * n + 1})
      compare<float>(tier, "upRow", t, c, dw, [&](auto& k, float* d) { k.upRow(p.data(), n, d, dw); });
    compare<float>(tier, "blendRows", t, c, n, [&](auto& k, float* d) { k.blendRows(p.data(), q.data(), 0.75f, d, n); });
    compare<float>(tier, "reconstruct", t, c, n, [&](auto& k, float* d) {
      k.reconstruct(p.data(), q.data(), r.data(), s.data(), 0.25f, wide.data(), d, n);
    });
    compare<double>(tier, "sumRow", t, c, 1, [&](auto& k, double* d) { *d = k.sumRow(p.data(), n); });
    compare<float>(tier, "limitLift", t, c, n, [&](auto& k, float* d) {
      std::memcpy(d, q.data(), size_t(n) * 4);
      k.limitLift(p.data(), d, n, 0.2f);
    });
    compare<uint64_t>(tier, "sum8", t, c, 1, [&](auto& k, uint64_t* d) { *d = k.sum8(b8.data(), n); });
    compare<uint64_t>(tier, "sum16", t, c, 1, [&](auto& k, uint64_t* d) { *d = k.sum16(b16.data(), n); });

    std::vector<double> codes(static_cast<size_t>(n));
    for (size_t i = 0; i < codes.size(); i++) codes[i] = (i % 3) ? double(wide[i]) * 255.0 : double(i % 256) + 0.5;
    compare<uint8_t>(tier, "store8", t, c, n,
                     [&](auto& k, uint8_t* d) { k.store8(wide.data(), d, n, 255.0, dither.data()); });
    compare<uint16_t>(tier, "store16", t, c, n,
                      [&](auto& k, uint16_t* d) { k.store16(wide.data(), d, n, 65535.0, dither.data()); });
    compare<uint8_t>(tier, "round8", t, c, n,
                     [&](auto& k, uint8_t* d) { k.round8(codes.data(), d, n, 255.0, dither.data()); });
    compare<uint16_t>(tier, "round16", t, c, n,
                      [&](auto& k, uint16_t* d) { k.round16(codes.data(), d, n, 1023.0, dither.data()); });

    std::vector<float> u = random(n, 0, 255), v = random(n, 0, 255), ratio = random(n, 0.8f, 1.5f);
    u[0] = v[0] = 127.5f;  // no chroma: the division by zero must not reach the output
    for (float cast : {0.0f, 0.03f}) {
      ChromaArgs a{127.5f, 255.0f, 511.5, 1023.0, double(cast), -double(cast), 1.2f, 0.7f, 0.9f};
      for (int simple = 0; simple < 2; simple++) {
        compare<double>(tier, simple ? "chroma simple" : "chroma luma_ratio", t, c, 2 * n, [&](auto& k, double* d) {
          k.chroma(a, u.data(), v.data(), simple ? nullptr : ratio.data(), simple ? nullptr : p.data(), d, d + n, n);
        });
      }
    }
  }
}

}  // namespace

int main() {
  const KernelTable* c = nullptr;
  Isa isa;
  selectKernels(0, &c, &isa);
  int tested = 0;
  for (int opt = 1; opt <= 5; opt++) {
    const KernelTable* t = nullptr;
    if (!selectKernels(opt, &t, &isa)) continue;
    testTier(isaName(isa), *t, *c);
    std::printf("%s checked\n", isaName(isa));
    tested++;
  }
  std::printf("%d tiers, %d failures\n", tested, failures);
  return failures ? 1 : 0;
}
