#include "vehicle/Contact.h"
#include <algorithm>
#include <cmath>

namespace race {

namespace {
constexpr float kStiff = 1e5f, kDamp = 1e4f, kFriction = 0.3f;  // per point in contact

struct Box { V3 c, ax, ay; float hx, hy; };
Box boxOf(const RaceCar& car) {
  const M3 R = car.rot().toMat3();
  V3 ax = R.col(0); ax.z = 0;
  ax = len(ax) > 1e-4f ? norm(ax) : V3{1, 0, 0};
  const Outline o = outlineOf(car.spec());
  return {car.pos() + ax * (0.5f * (o.ahead - o.behind)), ax, {-ax.y, ax.x, 0}, 0.5f * (o.ahead + o.behind), o.side};
}

V3 velAt(const RaceCar& c, V3 p) { return c.vel() + cross(c.angVel(), p - c.pos()); }

// points round `a`'s outline (five along each side, the middle of each end)
// inside `b`: push them out of b's nearest face
float pushCorners(RaceCar& a, const Box& A, RaceCar& b, const Box& B) {
  static const float kPts[12][2] = {{-1, -1}, {-0.5f, -1}, {0, -1}, {0.5f, -1}, {1, -1}, {-1, 1},
                                    {-0.5f, 1}, {0, 1}, {0.5f, 1}, {1, 1}, {1, 0}, {-1, 0}};
  float deepest = 0;
  for (const auto& k : kPts) {
    const float sx = k[1] == 0.f ? k[0] : 0.98f * k[0], sy = k[1];  // (the corners a little in, so that cars side by side are not pushed lengthways)
    const V3 p = A.c + A.ax * (sx * A.hx) + A.ay * (sy * A.hy);
    const V3 d = p - B.c;
    const float u = dot(d, B.ax), v = dot(d, B.ay);
    const float ox = B.hx - std::fabs(u), oy = B.hy - std::fabs(v);
    if (ox <= 0.f || oy <= 0.f) continue;
    // out through the nearer face
    const V3 n = ox < oy ? B.ax * (u > 0 ? 1.f : -1.f) : B.ay * (v > 0 ? 1.f : -1.f);
    const float depth = std::min(ox, oy);
    deepest = std::max(deepest, depth);
    V3 at = p; at.z = 0.5f * (a.pos().z + b.pos().z);
    const V3 rel = velAt(a, at) - velAt(b, at);
    const float vn = dot(rel, n);
    // closing: a blow to both (Damage.h). Each crushes as if it hit a
    // barrier at its own change of speed in a plastic collision: the closing
    // speed times the other's share of the mass (the barrier-equivalent
    // speed of accident reconstruction), so the lighter car takes more
    if (vn < -0.5f) {
      const float ma = a.spec().mass, mb = b.spec().mass;
      a.impact(at, n, -vn * mb / (ma + mb));
      b.impact(at, n * -1.f, -vn * ma / (ma + mb));
    }
    const float fn = std::max(0.f, kStiff * depth - kDamp * vn);
    V3 vt = rel - n * vn; vt.z = 0;
    const float vtl = len(vt);
    V3 f = n * fn;
    if (vtl > 1e-3f) f += vt * (-kFriction * fn * std::min(vtl / 0.5f, 1.f) / vtl);
    a.addExternalForce(f, at);
    b.addExternalForce(f * -1.f, at);
  }
  return deepest;
}
}  // namespace

float carContact(RaceCar& a, RaceCar& b) {
  const Box A = boxOf(a), B = boxOf(b);
  const V3 d = A.c - B.c;
  const float reach = std::hypot(A.hx, A.hy) + std::hypot(B.hx, B.hy);
  if (d.x * d.x + d.y * d.y > reach * reach || std::fabs(d.z) > 3.f) return 0.f;
  return std::max(pushCorners(a, A, b, B), pushCorners(b, B, a, A));
}

}  // namespace race
