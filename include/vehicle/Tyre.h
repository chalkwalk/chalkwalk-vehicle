#pragma once

namespace race {

// Pacejka "magic formula" tyre, combined slip on a friction ellipse.
// Defaults: a performance street / semi-slick tyre (priors from typical values
// in Pacejka, Tyre and Vehicle Dynamics, ch. 4; to calibrate later, A2).
struct TyreParams {
  float Bx = 12, Cx = 1.65f, Ex = 0.3f;   // longitudinal
  float By = 14, Cy = 1.3f, Ey = -0.6f;   // lateral (slip angle in rad: peak near 8.5°)
  float mu = 1.15f;                       // peak friction at the nominal load
  float fz0 = 3500;                       // nominal load, N
  float loadSens = 0.1f;                  // fraction of μ lost per nominal load added
  // cornering stiffness against load: K ∝ sin(2·atan(Fz / (pKy2·fz0))), which
  // grows more slowly than the load (Pacejka, Tyre and Vehicle Dynamics, 3rd
  // ed., eq. 4.E25; pKy2 = 2.0 in its example 205/60R15 set). 0: K ∝ Fz.
  float pKy2 = 2.0f;
  float relaxLen = 0.4f;                  // lateral relaxation length, m
  // nominal pneumatic trail (m) for self-aligning torque (~15-20% of contact
  // patch length; Pacejka, Tyre and Vehicle Dynamics, ch. 4)
  float trail0 = 0.045f;
  // a gravel tyre's tread: its blocks bite into a loose surface (grip x(1 +
  // looseBite*loose)) and squirm on a sealed one (x(1 - 0.2*looseBite));
  // 0 a road tyre (Surface.h loose; priors)
  float looseBite = 0.f;
  // studs: the factor on packed snow's grip, which is a winter tyre's without them (Surface.h Snow)
  float snowBite = 1.f;
  // what the inflation pressure changes (TyrePressure.h): the most cornering stiffness, the load it
  // is reached at, the stiffness along the wheel, and the trail
  float kyMax = 1.f, kyLoad = 1.f, kx = 1.f, trailMul = 1.f;
  float radius = 0.32f, inertia = 1.1f;   // wheel and tyre, m and kg·m²
};

struct TyreForce {
  float fx = 0, fy = 0;           // N, in the wheel frame (x along the wheel's heading)
  float mz = 0;                   // self-aligning torque, N·m (same sign as fy before breakaway)
  float slipRatio = 0, slipAngle = 0;  // -, rad
  float slipSpeed = 0;            // m/s of sliding at the contact patch
};

// vx, vy: contact-patch velocity in the wheel frame (m/s); omega: wheel spin
// (rad/s); fz: load (N); grip: the surface's factor
TyreForce tyreForce(const TyreParams&, float vx, float vy, float omega, float fz, float grip);
// the tyre on a loose surface (Surface.h loose, 0..1): the slip scale
// stretched (the peak at up to 2.5x the slip) and the shape factor taken
// toward a curve that barely falls past its peak (priors)
TyreParams onSurface(const TyreParams&, float loose);
// the factor a tyre's tread puts on a surface's grip (looseBite above)
inline float treadGrip(const TyreParams& p, float loose) {
  return loose > 0.f ? 1.f + p.looseBite * loose : 1.f - 0.2f * p.looseBite;
}
// the slip angle (rad) at which the tyre's pure lateral force peaks
float peakSlipAngle(const TyreParams&);
// the slip ratio at which the tyre's pure longitudinal force peaks
float peakSlipRatio(const TyreParams&);
// the smallest slip angle (rad) giving `fraction` of the peak lateral force
float slipAngleAt(const TyreParams&, float fraction);

}  // namespace race
