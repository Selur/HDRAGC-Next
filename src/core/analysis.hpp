// SPDX-License-Identifier: GPL-3.0-only
// Black point, white point and shadow threshold per frame from luma percentiles, smoothed over time.
#pragma once

#include <mutex>
#include <unordered_map>
#include <vector>

#include <cstddef>
#include <cstdint>

namespace hdragc {

struct TemporalSettings {
  bool autoPoints = true;
  float black = 0.0f, white = 0.0f;  // without autoPoints
  float shadowThreshold = 0.35f;     // <= 0: from the median
  float smoothing = 0.85f;
  bool window = false;               // mean over +-radius instead of the recursive filter
  int radius = 4;
  float sceneCut = 0.35f, sceneCutLow = 0.20f;
};

struct LumaPlane {
  const uint8_t* ptr = nullptr;
  ptrdiff_t stride = 0;
};

class LumaSource {
 public:
  virtual ~LumaSource() = default;
  // First plane of frame t, valid until the next call
  virtual LumaPlane luma(int t) = 0;
};

struct FrameState {
  float black, white, tau;
  bool dark;
};

// The state of a frame depends only on the clip, never on the order in which frames are requested: the recursive
// filter starts lead() frames earlier, where its start value has faded out. Statistics are measured once per frame.
class Analysis {
 public:
  Analysis(const TemporalSettings& s, int width, int height, int bits, int frames);

  // Frames whose statistics state(n) still needs. Measured statistics are never dropped, so a later state(n) reads
  // no other frame.
  std::vector<int> missing(int n);
  FrameState state(int n, LumaSource& source);

  int lead() const { return lead_; }

 private:
  struct Stats {
    float p[5];
    float contrast;
    FrameState raw;
  };
  void range(int n, int* first, int* last) const;
  Stats measure(const LumaPlane& y) const;
  static float sceneScore(const Stats& a, const Stats& b);

  TemporalSettings s_;
  int width_, height_, bits_, frames_, lead_;
  std::mutex lock_;
  std::unordered_map<int, Stats> stats_;
};

}  // namespace hdragc
