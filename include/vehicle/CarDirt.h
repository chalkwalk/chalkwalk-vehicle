#pragma once
// The dirt on a car's body: soil thrown by each wheel onto the panels behind it, and dust
// settling all over, most on the tail. For the picture only: it weighs and drags nothing.
//
// Where it goes follows the literature on soiling (Gaylard, Kirwan & Lockerby, "Surface
// contamination of cars: a review", Proc. IMechE D, 2017: the sides behind the wheels, and
// the tail, onto which the wake carries it back). Rain takes it off as it does a street's,
// exponentially with the depth fallen (Sartor & Boyd's wash-off, 1972), and a moving car
// drives into more of it than falls on a parked one. Every rate is a prior.
#include "vehicle/Surface.h"
#include <algorithm>
#include <cmath>

namespace race {

struct CarDirt {
  float soil[4] = {0, 0, 0, 0};  // thrown by each wheel: 0 clean .. 1 caked
  float dust = 0.f;              // 0 .. 1
  float washed = 0.f;            // how far what is left has been run into streaks by rain
  float tide = 0.f, caked = 0.f;  // it has stood in mud as high as this over the ground (m), and how much of that is left on it
  bool any() const { return caked > 0.004f || dust > 0.004f || std::max({soil[0], soil[1], soil[2], soil[3]}) > 0.004f; }

  // wheel i has rolled `metres` over s, slipping at `slip` m/s, the ground wet 0..1
  void roll(int i, SurfaceType s, float metres, float slip, float speed, float wet) {
    float soilM = 0.f, dustM = 0.f;  // metres to lay 63% of a full coat
    switch (s) {
      case SurfaceType::Grass: soilM = 220.f - 150.f * wet; break;
      case SurfaceType::Gravel: soilM = 400.f - 250.f * wet; dustM = 800.f; break;
      case SurfaceType::Dirt: soilM = 5000.f - 4200.f * wet; dustM = 6000.f; break;
      case SurfaceType::Sand: soilM = 5000.f - 3000.f * wet; dustM = 3000.f; break;
      case SurfaceType::Mud: soilM = 60.f; break;
      default: return;
    }
    const float fling = std::min(speed / 10.f, 1.f) * (1.f + std::min(slip / 4.f, 3.f));  // (a crawl throws nothing)
    const float a = std::min(metres * fling / soilM, 1.f), b = dustM > 0.f ? std::min(metres * fling * (1.f - wet) / dustM, 1.f) : 0.f;
    soil[i] += (1.f - soil[i]) * a;
    dust += (1.f - dust) * b;
    washed *= 1.f - std::min(a + b, 1.f);
  }
  // it stands so deep in liquid mud
  void wallow(float deep) {
    if (deep <= 0.05f) return;
    tide = caked > 0.05f ? std::max(tide, deep) : deep;
    caked = 1.f;
  }
  // or in water, moving through it at `speed`: that washes it off, in some ten seconds' wading (a prior), as high as it reaches
  void wade(float deep, float speed, float dt) {
    if (deep <= 0.05f || !any()) return;
    const float k = 1.f - std::exp(-dt * (0.3f + std::min(speed, 3.f)) / 12.f), reach = std::clamp(deep / 0.5f, 0.f, 1.f);
    for (float& x : soil) x *= 1.f - k * reach;
    dust *= 1.f - 0.5f * k * reach;
    caked *= 1.f - k * std::clamp(deep / std::max(tide, 0.1f), 0.f, 1.f);
  }
  // rain of mmH on the car for dt seconds at `speed`
  void rain(float mmH, float speed, float dt) {
    if (mmH <= 0.f || !any()) return;
    // 0.18 per mm is the usual figure for a street; smooth paint lets go more easily
    constexpr float kStreet = 0.18f, kPaint = 3.f, kDropFall = 6.5f;  // (a drop's fall, m/s)
    const float mm = mmH * dt / 3600.f * (1.f + speed / kDropFall);
    const float k = 1.f - std::exp(-kStreet * kPaint * mm);
    dust *= 1.f - k;
    caked *= 1.f - 0.6f * k;
    for (float& x : soil) x *= 1.f - 0.6f * k;  // (caked soil holds on longer)
    washed += (1.f - washed) * std::min(4.f * k, 1.f);
  }
};

}  // namespace race
