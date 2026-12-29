#include "vehicle/Sparks.h"
#include <algorithm>
#include <cmath>

namespace race {

float Sparks::rnd() {
  rng_ = rng_ * 1664525u + 1013904223u;
  return float(rng_ >> 8) / float(1u << 24);
}

void Sparks::rub(const Rub& r, float dt) {
  const float v = len(r.vel);
  if (v < 5.f || r.joules <= 0.f) return;
  owed_ += std::min(r.joules / kJoules, 2500.f * dt);  // (no more than the eye can tell apart)
  const V3 along = r.vel * (1.f / v), side = cross(r.out, along);
  while (owed_ >= 1.f) {
    owed_ -= 1.f;
    // dragged along with the metal, a little slower, and thrown off the surface in a low fan
    const float up = rnd(), wide = rnd() - 0.5f;
    Spark s;
    s.v = r.vel * (0.35f + 0.6f * rnd()) + r.out * ((0.04f + 0.13f * up * up) * v + 0.5f) + side * (wide * (0.16f * v + 1.f));
    s.p = r.at + r.out * 0.02f + side * ((rnd() - 0.5f) * 0.25f) - r.vel * (rnd() * dt);
    s.life = 0.15f + 0.55f * rnd() * rnd() + 0.1f * rnd();
    if (int(pool_.size()) < kCapacity) pool_.push_back(s);
    else { pool_[next_] = s; next_ = (next_ + 1) % size_t(kCapacity); }
  }
}

void Sparks::step(float dt, const std::function<float(float, float)>& groundZ) {
  size_t w = 0;
  for (size_t i = 0; i < pool_.size(); ++i) {
    Spark s = pool_[i];
    s.age += dt;
    if (s.age >= s.life) continue;
    s.v = s.v * std::max(0.f, 1.f - 1.6f * dt);
    s.v.z -= 9.81f * dt;
    s.p = s.p + s.v * dt;
    const float z = groundZ(s.p.x, s.p.y) + 0.01f;
    if (s.p.z < z) { s.p.z = z; s.v = V3{s.v.x * 0.8f, s.v.y * 0.8f, std::fabs(s.v.z) * 0.45f}; }
    pool_[w++] = s;
  }
  pool_.resize(w);
  if (next_ >= pool_.size()) next_ = 0;
}

}  // namespace race
