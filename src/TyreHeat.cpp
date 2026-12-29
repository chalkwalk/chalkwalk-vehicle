#include "vehicle/TyreHeat.h"
#include <algorithm>
#include <cmath>

namespace race {

void TyreHeat::step(const TyreHeatSpec& s, float slideW, float rollW, float fz, float v, float slip, float radius, float wet,
                    float loose, float dt, float patchScale, float airC, float roadC) {
  constexpr float kPi = 3.14159265f;
  const float D = 2.f * radius, area = kPi * D * s.width;
  // table B.1's masses are for a 0.355 m wide tyre: the same thickness on this one
  const float size = area / (kPi * 0.66f * 0.355f);
  const float treadJ = 0.5f * 2400.f * size, carcassJ = 9.5f * 1600.f * size;
  // on a loose surface the sliding is in the stones, not the rubber
  const float q1 = 0.60f * (1.f - loose) * slideW;  // p1: the mean of table B.5's four tyres
  // the air (eq. 3.79; air at 50 C), over the tread clear of the road
  // (whose contact is 0.20 m of the 0.355 m tread)
  const float patch = patchScale * 0.56f * s.width * 0.056f * std::pow(std::max(fz, 0.f) * 1e-3f, 0.7f);
  const float L = 1.f / (1.f / D + 1.f / s.width);
  const float h = 0.0278f / L * 0.0239f * std::pow(std::max(std::fabs(v), 0.5f) * L / 1.8e-5f, 0.805f);
  const float air = h * std::max(area - patch, 0.f) * (1.f + 4.f * wet);  // (spray: a prior)
  // the road, through the patch: 0.3 of it rolling straight, 0.8 at the limit, as the
  // table prints them (cs1, cs2). The text says the part that sticks shrinks towards the
  // limit, which would be the other way round; but the heat constants were fitted to telemetry
  // with these, and swapped they leave a slick at 40 C all lap
  const float stuck = 0.3f + 0.5f * std::clamp(slip, 0.f, 1.f);
  const float road = 12000.f * patch * stuck * (1.f - 0.7f * loose);
  const float in = 220.f * area;  // p3, the mean of table B.5
  roadC += (airC - roadC) * wet;
  // semi-implicit: at rest with a hot tyre nothing overshoots
  const float k = dt / treadJ;
  treadC = (treadC + k * (q1 + air * airC + road * roadC + in * carcassC)) / (1.f + k * (air + road + in));
  // and off the sidewalls to the air (Kelly & Sharp have this, West leaves it out, and a carcass
  // that only cools through its tread was still climbing past 160 C after four laps). Two
  // sidewalls of about 0.3 of the radius high, at the tread's coefficient: priors
  const float walls = 2.f * kPi * 0.51f * radius * radius * h * (1.f + 4.f * wet);
  carcassC += dt / carcassJ * (rollW + in * (treadC - carcassC) - walls * (carcassC - airC));
  treadC = std::min(treadC, 300.f);

  const float cold = std::max(s.lowC - treadC, 0.f), hot = std::max(treadC - s.highC, 0.f);
  // (graining needs the tread to be worked: nothing wears standing still)
  const float worked = std::min(q1 / 5000.f, 1.f);
  const float rate = 0.09f * std::pow(q1 / 150000.f, 1.6f) + worked * (0.4e-5f * cold * cold + 0.8e-5f * hot * hot);  // mm/s, table B.4
  wornMm = std::min(wornMm + s.wearRate * rate * dt, s.depthMm);
}

float TyreHeat::grip(const TyreHeatSpec& s) const {
  float g = 1.f;
  if (treadC < s.lowC) {
    const float x = std::min((s.lowC - treadC) / std::max(s.lowC - 20.f, 1.f), 1.2f);
    g -= (1.f - s.cold) * x * x;  // flat at the window's edge, then falling away
  } else if (treadC > s.highC) {
    const float x = std::min((treadC - s.highC) / 60.f, 1.f);
    g -= 0.20f * x * x;
  }
  return g * (1.f - (1.f - s.wornGrip) * wornMm / s.depthMm);
}

}  // namespace race
