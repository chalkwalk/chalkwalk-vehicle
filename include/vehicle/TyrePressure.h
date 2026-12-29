#pragma once
// A tyre's inflation pressure and what it changes. The air is warmed by the carcass (TyreHeat.h) at a
// fixed volume, so the pressure follows the gas law. Check: GT World Challenge Asia's 2022-23 bulletins give
// GT3 slicks at least 1.40 bar cold and 2.00 bar hot, which is the gas law from 20 to 93 C.
//
// The effects take the form of the Magic Formula 6.1 (Pacejka, Tyre and Vehicle Dynamics, 3rd ed., eqs 4.E18-4.E40,
// after Besselink, Schmeitz & Pacejka 2010), against dp = (p - design) / design, with two published tyres' values:
// TNO's example 205/60R15 (also in the Chalmers thesis 193515, 2013) and a Continental 225/50R18.
//  - vertical spring: 1 + 0.71 dp (TNO; the Continental 0.85)
//  - cornering stiffness: the Continental's, down with pressure at a light load and up at a heavy one, as both
//    papers describe the general rule (the TNO example's falls at every load)
//  - stiffness along the wheel: TNO's; both fall
//  - contact length: MF-Swift's, from the squash on that spring; the self-aligning trail goes with it
//  - rolling resistance: p^-0.4 (both)
// Ours (a prior): peak grip best at the design pressure, 1.4% less at 20% off it. The two tyres' measured
// changes are as small but disagree in sign, and Besselink et al. found it to depend on the tyre.
#include <algorithm>
#include <cmath>

namespace race {

struct TyrePressureSpec {
  float coldBar = 2.3f;  // gauge, at 20 C
  float workC = 55.f;    // the carcass temperature it is chosen for: there the tyre is at its design pressure
};

inline float hotBar(float coldBar, float gasC) { return (coldBar + 1.013f) * (gasC + 273.15f) / 293.15f - 1.013f; }
inline float designBar(const TyrePressureSpec& s) { return hotBar(s.coldBar, s.workC); }

struct PressureEffect {
  float spring = 1, kyMax = 1, kyLoad = 1, kx = 1, grip = 1, roll = 1;
};
inline PressureEffect pressureEffect(float dp) {
  dp = std::clamp(dp, -0.6f, 0.6f);
  PressureEffect e;
  e.spring = 1.f + 0.7098f * dp;
  e.kyMax = 1.f + 0.2719f * dp;
  e.kyLoad = 1.f + 0.8326f * dp;
  e.kx = 1.f - 0.3489f * dp + 0.3820f * dp * dp;
  e.grip = 1.f - 0.35f * dp * dp;
  e.roll = std::pow(1.f + dp, -0.4f);
  return e;
}
// half the contact patch's length, m: load (N), the vertical spring (N/m), free radius (m)
inline float patchHalfLength(float fz, float spring, float radius) {
  const float x = std::max(fz, 0.f) / (spring * radius);
  return radius * (0.7308f * x + 0.6715f * std::sqrt(x));
}

}  // namespace race
