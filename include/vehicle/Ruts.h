#pragma once
// Ruts: how far wheels have pressed down soft ground (sand, mud, a gravel trap's bed, deep snow), in cells of an eighth of a metre, kept only where a wheel has
// been. The car's physics cuts them and stands in them; the renderer lowers the ground by them. No GL here.
//
// The n-th pass over the same place takes a rut to z1 n^(1/a), z1 being the first's: the multi-pass rule used for forest and farm
// machines, a from 2 to 3 (read in a web search's summary of Saarilahti's soil interaction model after Abebe, not in the papers;
// 2.5 here). So each piece of a pass adds to the a-th power of the depth, and a wheel that spins where it stands digs in as if it
// had gone as far as it has slipped. In gravel z1 is what the trap's own drag asks for: the push of the stones on a wheel sunk by z
// acts about half way up the arc it touches, so drag / load = tan(theta / 2) with z = r (1 - cos theta): 0.20 to 0.36 (Surface.h, slow
// to 20 m/s) is 2.5 to 7 cm; 5 under a road car's wheel. Priors: that half, the other z1, how a wheel's load changes it, how deep the soft ground goes, the soil heaped beside.
#include "vehicle/Math.h"
#include "vehicle/Ground.h"
#include <array>
#include <unordered_map>
#include <vector>

namespace race {

class Ruts {
 public:
  static constexpr float kCell = 0.125f;
  static constexpr int kWindow = 512;       // cells a side, for the renderer: 64 m
  static constexpr float kPower = 2.5f;     // a
  static constexpr float kPatch = 0.25f;    // a pass: the wheel gone this far on (its contact's length)
  static constexpr float kScale = 0.40f;    // m to a signed byte's whole
  static constexpr float kHeap = 0.07f;     // the most soil heaped beside a rut
  static float first(SurfaceType t) { return t == SurfaceType::Gravel ? 0.070f : t == SurfaceType::DeepSnow ? 0.090f : t == SurfaceType::Sand ? 0.030f : t == SurfaceType::Mud ? 0.035f : 0.f; }   // z1 under 5 kN
  static float deepest(SurfaceType t) { return t == SurfaceType::Gravel ? 0.16f : t == SurfaceType::DeepSnow ? 0.20f : t == SurfaceType::Sand ? 0.22f : t == SurfaceType::Mud ? 0.10f : 0.f; }   // firm ground below (the course's mud has ruts of its own already)
  static bool soft(SurfaceType t) { return first(t) > 0.f; }

  // a wheel at p on soft ground, its tread half so wide, going along `way` (level, unit) under so many newtons, has rolled and
  // slipped so far (m). How much of what a first pass takes was still to be pressed down (1 fresh ground .. 0 as deep as it goes)
  float press(V3 p, V3 way, float half, float load, float gone, SurfaceType on);
  float depth(float x, float y) const;  // smooth between cells; below 0 where soil is heaped
  // the ground as the ruts have left it; walls: they push on a wheel (a 4x4 course). In a trap or deep snow the sinking's drag
  // is in the surface's own rolling resistance already, so only the height falls
  void apply(GroundHit& h, float x, float y, bool walls) const;
  bool coarse = false;  // off a 4x4 course: the ground is drawn too coarsely to sink, and is only shaded
  bool empty() const { return tiles_.empty(); }
  void clear() { tiles_.clear(); changed_ = true; }
  // the window round (x, y), a signed byte a cell (depth / kScale), each cell at its own place modulo the window; false if
  // nothing changed since the last call for the same square
  bool window(float x, float y, std::vector<signed char>& out);

 private:
  static constexpr int kTile = 32;
  using Tile = std::array<float, kTile * kTile>;
  float& cell(int ix, int iy);
  float at(int ix, int iy) const;
  std::unordered_map<long long, Tile> tiles_;
  bool changed_ = true;
  int atX_ = 1 << 30, atY_ = 1 << 30;
};

}  // namespace race
