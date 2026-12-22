// SPDX-License-Identifier: GPL-3.0-only
// Parameters shared by both host interfaces.
#pragma once

#include <initializer_list>
#include <stdexcept>
#include <string>

#include "core/filter.hpp"

namespace hdragc {

class Args {
 public:
  virtual ~Args() = default;
  virtual bool has(const char* name) const = 0;
  virtual int i(const char* name, int def) const = 0;
  virtual bool b(const char* name, bool def) const = 0;
  virtual double f(const char* name, double def) const = 0;
  virtual std::string s(const char* name, const std::string& def) const = 0;
};

// Settings from the arguments; bits: sample size of the input. Throws std::runtime_error.
inline Settings buildSettings(const Args& a, int bits) {
  auto choice = [&](const char* name, int def, std::initializer_list<const char*> values) {
    if (!a.has(name)) return def;
    const std::string v = a.s(name, "");
    std::string list;
    int k = 0;
    for (const char* value : values) {
      if (v == value) return k;
      list += (k++ ? ", \"" : "\"") + std::string(value) + "\"";
    }
    throw std::runtime_error(std::string(name) + " must be one of " + list + ".");
  };
  auto f = [&](const char* name, float def) { return float(a.f(name, double(def))); };

  Settings s;
  s.strength = f("strength", s.strength);
  s.protect = f("protect_highlights", s.protect);
  s.temporal.black = f("black_point", s.temporal.black);
  s.temporal.white = f("white_point", s.temporal.white);
  s.temporal.autoPoints = a.b("auto_points", s.temporal.autoPoints);
  s.temporal.smoothing = f("temporal", s.temporal.smoothing);
  s.temporal.radius = a.i("temporal_radius", s.temporal.radius);
  s.temporal.window = choice("temporal_mode", 0, {"iir", "window"}) == 1;
  s.temporal.sceneCut = f("scene_cut", s.temporal.sceneCut);
  s.temporal.sceneCutLow = f("scene_cut_low", s.temporal.sceneCutLow);
  s.saturation = f("saturation", s.saturation);
  s.autoSaturation = a.b("auto_saturation", s.autoSaturation);
  s.chromaMode = ChromaMode(choice("chroma_mode", int(s.chromaMode), {"simple", "luma_ratio"}));
  s.lumaRatioMix = f("luma_ratio_mix", s.lumaRatioMix);
  s.chromaSoftknee = f("chroma_softknee", s.chromaSoftknee);
  s.levels = a.i("levels", s.levels);
  s.localMix = f("local_mix", s.localMix);
  s.temporal.shadowThreshold = f("shadow_threshold", s.temporal.shadowThreshold);
  s.maskGamma = f("mask_gamma", s.maskGamma);
  s.outputBits = a.i("output_bits", s.outputBits);
  s.dither = Dither(choice("dither", int(s.dither), {"none", "ordered", "blue"}));
  s.show = Show(choice("show", int(s.show), {"none", "base", "mask", "lift"}));
  s.natural = f("natural", s.natural);
  s.veil = f("veil", s.veil);
  s.opt = a.i("opt", s.opt);

  if (!(s.temporal.smoothing >= 0.0f && s.temporal.smoothing <= 0.99f))
    throw std::runtime_error("temporal must be 0.0-0.99.");
  if (s.temporal.radius < 0 || s.temporal.radius > 100) throw std::runtime_error("temporal_radius must be 0-100.");
  if (s.outputBits == 0) s.outputBits = bits;
  if (s.outputBits < 8 || s.outputBits > 16 || s.outputBits % 2)
    throw std::runtime_error("output_bits must be 0, 8, 10, 12, 14 or 16.");
  if (s.opt < -1 || s.opt > 5) throw std::runtime_error("opt must be between -1 and 5.");
  return s;
}

}  // namespace hdragc
