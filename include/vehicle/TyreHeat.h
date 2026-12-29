#pragma once
// A tyre's temperature and wear. Two lumps, the tread's surface layer and the
// carcass, after Kelly & Sharp's racing-tyre model as W. J. West extended it with a
// carcass ("Optimal Tyre Management for a Formula One Car", MEng dissertation,
// University of Pretoria, 2020, eqs 3.67-3.87, tables B.1, B.4, B.5: fitted to
// a car's telemetry). Into the tread goes a share of the power lost in sliding,
// out of it what the air and the road take and what passes to the carcass, which is
// warmed by its own flexing.
//
// Wear: abrasion as a power of the sliding power, more when the tread is
// overworked cold (graining) or overheated (blistering).
//
// What is ours, not theirs (priors): the grip lost outside a tyre's window and with
// wear, the windows of road, semi-slick and gravel tyres, how much slower those wear than
// a soft slick, and the cooling by water. The flexing is taken as the car's own rolling
// resistance instead of their fitted strain terms.

namespace race {

struct AirAndRoad { float airC, roadC; };  // how warm they are

constexpr float kAirC = 20.f, kRoadC = 30.f;  // early on a summer's afternoon (priors); at other hours RoadHeat's

struct TyreHeatSpec {
  float width = 0.205f;                // tread, m
  float lowC = 35.f, highC = 95.f;     // the window of full grip
  float cold = 0.95f;                  // grip left at 20 C
  float startC = 40.f;                 // fitted at: driven to the start, or from warmers
  float wearRate = 0.15f;              // against the dissertation's soft slick
  float depthMm = 7.f;                 // tread to lose
  float wornGrip = 0.95f;              // grip left when it is gone
  float flex = 0.015f;                 // the carcass's heating by flexing, over load x speed
};

struct TyreHeat {
  float treadC = 40.f, carcassC = 40.f;
  float wornMm = 0.f;
  void fit(const TyreHeatSpec& s) { treadC = carcassC = s.startC; wornMm = 0.f; }
  // slideW: power lost in the contact patch's slip (W); rollW: in the carcass's flexing;
  // fz: load (N); v: speed (m/s); slip: the slip against its peak (0 rolling, 1 at it);
  // radius (m); wet, loose: 0..1
  void step(const TyreHeatSpec&, float slideW, float rollW, float fz, float v, float slip, float radius, float wet, float loose, float dt,
            float patchScale = 1.f, float airC = kAirC, float roadC = kRoadC);  // patchScale: the contact patch against one at the design pressure
  // the grip its temperature and wear leave (1 in the window, new)
  float grip(const TyreHeatSpec&) const;
};

}  // namespace race
