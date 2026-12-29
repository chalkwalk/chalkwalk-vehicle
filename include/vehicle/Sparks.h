#pragma once
// Sparks off a car's metal dragged along the road or a concrete wall: chips torn off hot, burning as they fly. As many as
// the rubbing has power (RaceCar::takeRub: friction force times sliding speed). No GL here.
//
// Priors (no figures found; the look after race photographs): the energy a spark (kJoules), that rubbing below 5 m/s makes
// none, how fast and where they fly, half a second's life, the drag of a chip some 0.3 mm across.
#include "vehicle/Math.h"
#include <cstdint>
#include <functional>
#include <vector>

namespace race {

// metal rubbed along something hard since last asked
struct Rub {
  float joules = 0;
  V3 at, vel;     // where it was hardest, and how the metal went over the ground there, m/s
  V3 out{0, 0, 1};  // away from what it rubs on
};

struct Spark {
  V3 p, v;
  float age = 0, life = 0;
};

class Sparks {
 public:
  static constexpr int kCapacity = 1500;
  static constexpr float kJoules = 60.f;
  explicit Sparks(uint32_t seed = 4242u) : rng_(seed) { pool_.reserve(kCapacity); }
  void rub(const Rub&, float dt);
  void step(float dt, const std::function<float(float, float)>& groundZ);
  const std::vector<Spark>& all() const { return pool_; }
  static float heat(const Spark& s) { return s.age >= s.life ? 0.f : 1.f - s.age / s.life; }  // 1 fresh .. 0 out
  void clear() { pool_.clear(); }

 private:
  float rnd();
  std::vector<Spark> pool_;
  float owed_ = 0;
  uint32_t rng_;
  size_t next_ = 0;
};

}  // namespace race
