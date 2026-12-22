// SPDX-License-Identifier: GPL-3.0-only
#include "core/analysis.hpp"

#include <algorithm>
#include <cmath>

namespace hdragc {

Analysis::Analysis(const TemporalSettings& s, int width, int height, int bits, int frames)
    : s_(s), width_(width), height_(height), bits_(bits), frames_(frames) {
  // The weight of the start value is smoothing^lead: below 1/1024.
  lead_ = s.smoothing > 0.0f ? int(std::ceil(std::log(1.0 / 1024.0) / std::log(double(s.smoothing)))) : 1;
  lead_ = std::min(std::max(lead_, 8), 700);
}

void Analysis::range(int n, int* first, int* last) const {
  *first = std::max(0, n - (s_.window ? s_.radius : lead_));
  *last = s_.window ? std::min(frames_ - 1, n + s_.radius) : n;
}

std::vector<int> Analysis::missing(int n) {
  int first, last;
  range(n, &first, &last);
  std::vector<int> r;
  std::lock_guard<std::mutex> guard(lock_);
  for (int t = first; t <= last; t++)
    if (!stats_.count(t)) r.push_back(t);
  return r;
}

FrameState Analysis::state(int n, LumaSource& source) {
  for (int t : missing(n)) {
    const Stats st = measure(source.luma(t));
    std::lock_guard<std::mutex> guard(lock_);
    stats_.emplace(t, st);
  }

  int first, last;
  range(n, &first, &last);
  std::vector<Stats> v;
  v.reserve(size_t(last - first + 1));
  {
    std::lock_guard<std::mutex> guard(lock_);
    for (int t = first; t <= last; t++) v.push_back(stats_.at(t));
  }

  if (s_.window) {
    FrameState sum{0.0f, 0.0f, 0.0f, false};
    for (const Stats& st : v) {
      sum.black += st.raw.black;
      sum.white += st.raw.white;
      sum.tau += st.raw.tau;
    }
    const float count = float(v.size());
    return {sum.black / count, sum.white / count, sum.tau / count, false};
  }

  // Recursive filter with two scene thresholds: above the upper one it restarts at once, between them only if two
  // frames in a row are suspect (a single one, such as a flash, just moves it faster).
  const float alpha = 1.0f - s_.smoothing;
  FrameState cur = v[0].raw;
  bool suspect = false;
  for (size_t i = 1; i < v.size(); i++) {
    const FrameState& r = v[i].raw;
    const float score = sceneScore(v[i - 1], v[i]);
    float a = alpha;
    if (score >= s_.sceneCut || (score >= s_.sceneCutLow && suspect)) {
      cur = r;
      suspect = false;
      continue;
    }
    suspect = score >= s_.sceneCutLow;
    if (suspect) a = std::min(1.0f, alpha * 2.5f);
    cur = {cur.black + a * (r.black - cur.black), cur.white + a * (r.white - cur.white),
           cur.tau + a * (r.tau - cur.tau), r.dark};
  }
  return cur;
}

Analysis::Stats Analysis::measure(const LumaPlane& y) const {
  const int bins = 1 << bits_;
  std::vector<uint32_t> hist(size_t(bins), 0);
  for (int row = 0; row < height_; row++) {
    const uint8_t* p = y.ptr + row * y.stride;
    if (bits_ == 8) {
      for (int x = 0; x < width_; x++) hist[p[x]]++;
    } else {
      const uint16_t* q = reinterpret_cast<const uint16_t*>(p);
      for (int x = 0; x < width_; x++) hist[size_t(std::min(int(q[x]), bins - 1))]++;
    }
  }

  static const double quantiles[7] = {0.01, 0.05, 0.25, 0.50, 0.75, 0.95, 0.99};
  const double total = double(uint64_t(width_) * uint64_t(height_));
  float value[7];
  uint64_t sum = 0;
  int q = 0;
  for (int i = 0; i < bins && q < 7; i++) {
    sum += hist[size_t(i)];
    while (q < 7 && sum >= uint64_t(total * quantiles[q])) value[q++] = float(i) / float(bins - 1);
  }
  while (q < 7) value[q++] = 1.0f;

  Stats r;
  r.p[0] = value[0];
  r.p[1] = value[2];
  r.p[2] = value[3];
  r.p[3] = value[4];
  r.p[4] = value[6];
  r.contrast = value[5] - value[1];
  r.raw.black = s_.black;
  r.raw.white = s_.white;
  if (s_.autoPoints) {
    // Guard band around the percentiles, and only a part of the full stretch: no crushed shadows, no haze.
    constexpr float stretch = 0.6f;
    r.raw.black = std::max(r.p[0] - 0.10f, 0.0f) * stretch;
    r.raw.white = 1.0f - (1.0f - std::min(r.p[4] + 0.05f, 1.0f)) * stretch;
  }
  r.raw.dark = r.p[2] < 0.25f;
  if (s_.shadowThreshold > 0.0f) {
    r.raw.tau = s_.shadowThreshold;
  } else {
    r.raw.tau = r.raw.dark ? 0.45f : std::min(0.45f, std::max(0.20f, r.p[2]));
  }
  return r;
}

float Analysis::sceneScore(const Stats& a, const Stats& b) {
  float shift = 0.0f;
  for (int i = 0; i < 5; i++) shift += std::min(1.0f, std::fabs(a.p[i] - b.p[i]) / 0.125f);
  shift /= 5.0f;
  const float median = std::min(1.0f, std::fabs(a.p[2] - b.p[2]) / 0.25f);
  const float contrast = std::min(1.0f, std::fabs(a.contrast - b.contrast) / std::max(a.contrast, 0.05f));
  return 0.6f * shift + 0.25f * contrast + 0.15f * median;
}

}  // namespace hdragc
