// SPDX-License-Identifier: GPL-3.0-only
// Single-thread speed of every kernel tier on a synthetic YUV 4:2:0 frame: bench [width height] [bits]
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <vector>

#include "core/filter.hpp"

using namespace hdragc;

namespace {

struct Source : LumaSource {
  LumaPlane plane;
  LumaPlane luma(int) override { return plane; }
};

}  // namespace

int main(int argc, char** argv) {
  Format f;
  f.width = argc > 2 ? std::atoi(argv[1]) : 1920;
  f.height = argc > 2 ? std::atoi(argv[2]) : 1080;
  f.bits = f.outBits = argc > 3 ? std::atoi(argv[3]) : 8;
  f.subW = f.subH = 1;
  const int bytes = f.bits > 8 ? 2 : 1;
  std::vector<uint8_t> in[3], out[3];
  ConstPlanes src;
  Planes dst;
  uint32_t state = 1;
  for (int p = 0; p < 3; p++) {
    const int w = p ? f.width / 2 : f.width, h = p ? f.height / 2 : f.height;
    in[p].resize(size_t(w) * h * bytes);
    out[p].resize(in[p].size());
    for (int y = 0; y < h; y++) {
      for (int x = 0; x < w; x++) {
        state = state * 1664525u + 1013904223u;
        const double v = (0.1 + 0.6 * x / w * y / h + 0.02 * (state >> 24) / 255.0) * ((1 << f.bits) - 1);
        if (bytes == 1) {
          in[p][size_t(y) * w + x] = uint8_t(v);
        } else {
          reinterpret_cast<uint16_t*>(in[p].data())[size_t(y) * w + x] = uint16_t(v);
        }
      }
    }
    src.ptr[p] = in[p].data();
    dst.ptr[p] = out[p].data();
    src.stride[p] = dst.stride[p] = w * bytes;
  }
  Source luma;
  luma.plane = {src.ptr[0], src.stride[0]};
  for (int opt = 0; opt <= 5; opt++) {
    const KernelTable* t;
    Isa isa;
    if (!selectKernels(opt, &t, &isa)) continue;
    Settings s;
    s.opt = opt;
    const int frames = 60;
    Filter filter(s, f, frames + 1);
    filter.render(0, src, luma, dst);
    const auto t0 = std::chrono::steady_clock::now();
    for (int n = 1; n <= frames; n++) filter.render(n, src, luma, dst);
    const std::chrono::duration<double, std::milli> ms = std::chrono::steady_clock::now() - t0;
    std::printf("%-7s %7.2f ms/frame\n", isaName(isa), ms.count() / frames);
  }
  return 0;
}
