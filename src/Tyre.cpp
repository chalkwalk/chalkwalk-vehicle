#include "vehicle/Tyre.h"
#include <algorithm>
#include <cmath>
#include <cstdlib>

namespace race {
namespace {

float mf(float B, float C, float E, float x) {
  const float bx = B * x;
  return std::sin(C * std::atan(bx - E * (bx - std::atan(bx))));
}

// the slip at which the pure-slip curve peaks, 0 .. 1: where its sine is 1, C atan(y - E (y - atan y)) = a quarter turn, with y = B x.
// (Solved, not searched for: ground that changes from place to place asks for another curve at every step, and a search of forty
// steps was 42 % of the game's work on its main thread in a race on gravel)
float findPeakSlip(float B, float C, float E) {
  if (C <= 1.f) return 1.f;  // (it only rises)
  const float want = std::tan(1.5707963f / C);
  float y = want;
  for (int i = 0; i < 8; ++i) {
    const float off = y - E * (y - std::atan(y)) - want, slope = 1.f - E * (1.f - 1.f / (1.f + y * y));
    if (slope < 1e-3f) break;
    y = std::max(y - off / slope, 0.f);
    if (std::fabs(off / slope) < 1e-5f * y) break;
  }
  return std::min(y / B, 1.f);
}

// the last few asked for are kept: a car asks for the same handful every step
float peakSlip(float B, float C, float E) {
  struct Kept { float B, C, E, at; };
  static thread_local Kept kept[16] = {};
  static thread_local int next = 0;
  for (const Kept& k : kept)
    if (k.B == B && k.C == C && k.E == E && k.at > 0.f) return k.at;
  const float at = findPeakSlip(B, C, E);
  kept[next] = {B, C, E, at};
  next = (next + 1) % 16;
  return at;
}

}  // namespace

TyreParams onSurface(const TyreParams& p, float loose) {
  if (loose <= 0.f) return p;
  TyreParams q = p;
  const float stretch = 1.f / (1.f + 1.5f * loose);
  q.Bx *= stretch;
  q.By *= stretch;
  q.Cx -= (q.Cx - 1.1f) * loose;
  q.Cy -= (q.Cy - 1.05f) * loose;
  q.Ex += (0.5f - q.Ex) * loose * 0.5f;
  q.Ey += (0.f - q.Ey) * loose * 0.5f;
  return q;
}

float peakSlipAngle(const TyreParams& p) { return peakSlip(p.By, p.Cy, p.Ey); }
float peakSlipRatio(const TyreParams& p) { return peakSlip(p.Bx, p.Cx, p.Ex); }

float slipAngleAt(const TyreParams& p, float fraction) {
  float lo = 0.f, hi = peakSlip(p.By, p.Cy, p.Ey);
  const float target = fraction * mf(p.By, p.Cy, p.Ey, hi);
  for (int i = 0; i < 40; ++i) {
    const float m = 0.5f * (lo + hi);
    (mf(p.By, p.Cy, p.Ey, m) < target ? lo : hi) = m;
  }
  return 0.5f * (lo + hi);
}

TyreForce tyreForce(const TyreParams& p, float vx, float vy, float omega, float fz, float grip) {
  TyreForce f;
  if (fz <= 0.f) return f;
  // below 3 m/s the slips are taken against 3 m/s: forces become proportional to
  // the sliding speed, which keeps a parked or crawling car stable
  const float den = std::max(std::fabs(vx), 3.f);
  const float slideX = omega * p.radius - vx;
  f.slipRatio = slideX / den;
  f.slipAngle = std::atan2(vy, den);
  f.slipSpeed = std::hypot(slideX, vy);

  const float mu = p.mu * grip * std::max(1.f - p.loadSens * (fz / p.fz0 - 1.f), 0.3f);
  const float D = mu * fz;
  // combined slip: each slip normalised by its peak, one magnitude on a
  // friction ellipse, each pure curve evaluated there and split back
  // the peaks of the pure curves, kept for the last few parameter sets (the
  // four wheels may be on different surfaces)
  struct Peak { float key[6]; float kp, ap; };
  static thread_local Peak cache[6] = {};
  static thread_local int next = 0;
  float kp = 0.f, ap = 0.f;
  {
    const float key[6] = {p.Bx, p.Cx, p.Ex, p.By, p.Cy, p.Ey};
    int hit = -1;
    for (int i = 0; i < 6 && hit < 0; ++i)
      if (std::equal(key, key + 6, cache[i].key)) hit = i;
    if (hit < 0) {
      hit = next;
      next = (next + 1) % 6;
      std::copy(key, key + 6, cache[hit].key);
      cache[hit].kp = peakSlip(p.Bx, p.Cx, p.Ex);
      cache[hit].ap = peakSlip(p.By, p.Cy, p.Ey);
    }
    kp = cache[hit].kp;
    ap = cache[hit].ap;
  }
  // the lateral stiffness factor for this load: K(Fz)/K(fz0) against D(Fz)/D(fz0)
  float By = p.By, apL = ap;
  if (p.pKy2 > 0.f) {
    const float kRel = p.kyMax * std::sin(2.f * std::atan(fz / (p.pKy2 * p.kyLoad * p.fz0))) / std::sin(2.f * std::atan(1.f / p.pKy2));
    const float muRel = std::max(1.f - p.loadSens * (fz / p.fz0 - 1.f), 0.3f);
    By = p.By * kRel / (muRel * fz / p.fz0);
    apL = ap * p.By / By;  // the curve's shape is in B·α: its peak moves with B
  }
  const float sx = f.slipRatio * p.kx / kp, sy = std::tan(f.slipAngle) / std::tan(apL);
  const float s = std::hypot(sx, sy);
  if (s < 1e-9f) return f;
  const float fx0 = D * mf(p.Bx, p.Cx, p.Ex, s * kp);
  const float fy0 = D * mf(By, p.Cy, p.Ey, s * apL);
  f.fx = fx0 * sx / s;
  f.fy = -fy0 * sy / s;
  // well past the peak the whole patch slides, and the force points straight
  // against the slide (Pacejka 3rd ed., 4.3.2). The split by normalised slip
  // above does not: with its peak slip ratio below its peak slip angle, a
  // locked or spinning steered wheel pushed the car away from the way it
  // was steered. Blended in from the peak to 3x it, or as the sliding speed goes
  // from half the travelling speed to all of it (a locked wheel: on deep gravel
  // the peak lies past that). Both spans are priors.
  const float part = f.slipSpeed / std::max(std::hypot(vx, vy), 3.f);
  const float full = std::max(std::min((s - 1.f) / 2.f, 1.f), std::min((part - 0.5f) / 0.45f, 1.f));
  if (full > 0.f && f.slipSpeed > 1e-3f) {
    const float w = full * full * (3.f - 2.f * full);
    const float dx = slideX / f.slipSpeed, dy = -vy / f.slipSpeed;
    const float m = std::hypot(fx0 * dx, fy0 * dy);
    f.fx += w * (m * dx - f.fx);
    f.fy += w * (m * dy - f.fy);
  }
  // Pacejka §3.2, a blended brush model's pneumatic trail: peaks well before
  // peak lateral grip and lightens sharply toward breakaway (full sliding ~1.8·tan(α_p))
  const float u = std::fabs(std::tan(f.slipAngle)) / std::max(1.8f * std::tan(apL), 1e-3f);
  float trailShare = -0.10f;
  if (u < 1.f) {
    const float free = 1.f - u;
    const float brush = (free * free * free) / (free + (u * u) / 3.f);
    trailShare = free * free + u * brush;
  } else {
    trailShare = std::max(0.f - 0.15f * (u - 1.f), -0.12f);
  }
  f.mz = f.fy * (p.trail0 * p.trailMul * trailShare);
  return f;
}

}  // namespace race
