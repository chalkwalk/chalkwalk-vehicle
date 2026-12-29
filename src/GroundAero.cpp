#include "vehicle/GroundAero.h"
#include "vehicle/RaceCar.h"
#include "vehicle/Ground.h"
#include <algorithm>
#include <cmath>

namespace race {
namespace {
constexpr float kChord = 0.33f;     // m, the front wing's main plane (a prior)
constexpr float kWingUp = 0.056f;   // m, its underside over the road as the model is drawn
constexpr float kWingAhead = 0.90f; // m, before the front axle
constexpr float kStep = 0.04f;      // m: the floor is a plank 0.3 m wide with the rest 50 mm above it (Damage's and the body's: FIA 2000, 3.12), so its mean
constexpr float kFade = 0.12f;      // m: the gap at which half of what the floor gains is gone (a prior)
constexpr float kLow = 0.050f;      // m: the gap the floor is best at; closer, it chokes (a prior)
constexpr float kEvery = 0.004f;    // s between looks at the ground
// the floor in three places from its front edge to the rear axle: their shares of it, weighted to the diffuser, and how much of each the front axle
// carries. With the wings' own places they put 40% of the whole on the front axle, as the car's balance was
constexpr float kPart[3] = {0.12f, 0.33f, 0.55f}, kOnFront[3] = {0.89f, 0.50f, 0.f};
constexpr float kFloorFront = kPart[0] * kOnFront[0] + kPart[1] * kOnFront[1];
constexpr float kLeverFront = 1.30f, kLeverRear = 1.20f;  // (each wing's hold on its own axle, by where it stands)

float gapAt(const RaceCarSpec& s, int k) {  // the floor's, standing
  const float f = std::max(s.clearance, 0.f), r = s.clearanceRear >= 0.f ? s.clearanceRear : f;
  return f + (r - f) * (k == 0 ? 0.11f : 0.5f * float(k)) + kStep;
}
GroundAero::Share sum(const float (&gives)[3], float wing) {
  GroundAero::Share s;
  s.wing = wing;
  s.floorFront = s.floorRear = 0.f;
  for (int k = 0; k < 3; ++k) {
    s.floorFront += kPart[k] * kOnFront[k] / kFloorFront * gives[k];
    s.floorRear += kPart[k] * (1.f - kOnFront[k]) / (1.f - kFloorFront) * gives[k];
  }
  return s;
}
}  // namespace

float GroundAero::wing(float gap) {
  const float h = std::max(gap, 0.f) / kChord;
  if (h < 0.09f) return 1.3f + 0.7f * h / 0.09f;  // stalling
  return 1.f + std::exp(-(h - 0.09f) / 0.12f);
}

float GroundAero::floor(float gap) {
  const float h = std::max(gap, 0.f), at = std::max(h, kLow) / kFade;
  return (0.15f + 0.85f / (1.f + at * at)) * (h < kLow ? 0.6f + 0.4f * h / kLow : 1.f);  // (some of it is the diffuser's own, ground or none)
}

GroundAero::Share GroundAero::still(const RaceCarSpec& s) {
  float g[3];
  for (int k = 0; k < 3; ++k) g[k] = floor(gapAt(s, k) + s.bodyUp) / floor(gapAt(s, k));
  return sum(g, wing(kWingUp + s.bodyUp) / wing(kWingUp));
}

void GroundAero::step(const RaceCarSpec& s, const Ground& t, V3 pos, const M3& R, float frontX, float rearX, float speed, float dt) {
  since_ += dt;
  if (since_ >= kEvery) {
    since_ = 0.f;
    // (its lowest gap is what is left when the plank is on the ground)
    auto gap = [&](float x, float y, float z) {
      const V3 p = pos + R.mul(V3{x, y, z + s.modelZ()});
      const GroundHit h = t.query(p.x, p.y);
      return std::max((p.z - h.height) * h.normal.z, 0.f);
    };
    float g[3] = {0, 0, 0}, w = 0.f;
    const float at[3] = {frontX - 0.33f, 0.5f * (frontX + rearX), rearX};
    for (float y : {0.45f, -0.45f}) {
      w += 0.5f * wing(gap(frontX + kWingAhead, y, kWingUp)) / wing(kWingUp);
      for (int k = 0; k < 3; ++k) g[k] += 0.5f * floor(gap(at[k], y, gapAt(s, k))) / floor(gapAt(s, k));
    }
    want_ = sum(g, w);
  }
  const float k = 1.f - std::exp(-dt * std::clamp(speed / s.wheelbase, 2.f, 50.f));
  now_.wing += (want_.wing - now_.wing) * k;
  now_.floorFront += (want_.floorFront - now_.floorFront) * k;
  now_.floorRear += (want_.floorRear - now_.floorRear) * k;
}

float GroundAero::front(const Share& s, float frontWing, float rearWing) {
  return kFront * kLeverFront * s.wing * frontWing + kFloor * kFloorFront * s.floorFront - kRear * (kLeverRear - 1.f) * rearWing;
}
float GroundAero::rear(const Share& s, float frontWing, float rearWing) {
  return kRear * kLeverRear * rearWing + kFloor * (1.f - kFloorFront) * s.floorRear - kFront * (kLeverFront - 1.f) * s.wing * frontWing;
}

}  // namespace race
