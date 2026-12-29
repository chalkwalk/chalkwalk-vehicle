#pragma once
// Small vector, quaternion and matrix types for the race test bed.
// World: Z up. Car body: X forward, Y left, Z up.
#include <cmath>

namespace race {

struct V3 {
  float x = 0, y = 0, z = 0;
  V3() = default;
  constexpr V3(float a, float b, float c) : x(a), y(b), z(c) {}
  V3 operator+(V3 o) const { return {x + o.x, y + o.y, z + o.z}; }
  V3 operator-(V3 o) const { return {x - o.x, y - o.y, z - o.z}; }
  V3 operator-() const { return {-x, -y, -z}; }
  V3 operator*(float s) const { return {x * s, y * s, z * s}; }
  V3 operator/(float s) const { return {x / s, y / s, z / s}; }
  V3& operator+=(V3 o) { x += o.x; y += o.y; z += o.z; return *this; }
  V3& operator-=(V3 o) { x -= o.x; y -= o.y; z -= o.z; return *this; }
  V3& operator*=(float s) { x *= s; y *= s; z *= s; return *this; }
};
inline V3 operator*(float s, V3 v) { return v * s; }
inline float dot(V3 a, V3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline V3 cross(V3 a, V3 b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }
inline float len(V3 a) { return std::sqrt(dot(a, a)); }
inline V3 norm(V3 a) { const float l = len(a); return l > 1e-12f ? a / l : V3{0, 0, 0}; }
inline bool finite(V3 a) { return std::isfinite(a.x) && std::isfinite(a.y) && std::isfinite(a.z); }

struct M3 {
  float m[3][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
  V3 mul(V3 v) const {
    return {m[0][0] * v.x + m[0][1] * v.y + m[0][2] * v.z, m[1][0] * v.x + m[1][1] * v.y + m[1][2] * v.z,
            m[2][0] * v.x + m[2][1] * v.y + m[2][2] * v.z};
  }
  M3 transpose() const {
    M3 t;
    for (int i = 0; i < 3; ++i)
      for (int j = 0; j < 3; ++j) t.m[i][j] = m[j][i];
    return t;
  }
  V3 col(int j) const { return {m[0][j], m[1][j], m[2][j]}; }
};

struct Quat {
  float w = 1, x = 0, y = 0, z = 0;
  static Quat axisAngle(V3 axis, float a) {
    const V3 n = norm(axis);
    const float s = std::sin(0.5f * a);
    return {std::cos(0.5f * a), n.x * s, n.y * s, n.z * s};
  }
  Quat mul(const Quat& q) const {
    return {w * q.w - x * q.x - y * q.y - z * q.z, w * q.x + x * q.w + y * q.z - z * q.y,
            w * q.y - x * q.z + y * q.w + z * q.x, w * q.z + x * q.y - y * q.x + z * q.w};
  }
  Quat conj() const { return {w, -x, -y, -z}; }
  Quat normalized() const {
    const float l = std::sqrt(w * w + x * x + y * y + z * z);
    return {w / l, x / l, y / l, z / l};
  }
  M3 toMat3() const {
    M3 r;
    r.m[0][0] = 1 - 2 * (y * y + z * z); r.m[0][1] = 2 * (x * y - w * z); r.m[0][2] = 2 * (x * z + w * y);
    r.m[1][0] = 2 * (x * y + w * z); r.m[1][1] = 1 - 2 * (x * x + z * z); r.m[1][2] = 2 * (y * z - w * x);
    r.m[2][0] = 2 * (x * z - w * y); r.m[2][1] = 2 * (y * z + w * x); r.m[2][2] = 1 - 2 * (x * x + y * y);
    return r;
  }
  V3 rotate(V3 v) const { return toMat3().mul(v); }
  // advance by world-frame angular velocity omega over dt
  Quat integrate(V3 omega, float dt) const {
    const Quat q{0, omega.x, omega.y, omega.z};
    const Quat d = q.mul(*this);
    return Quat{w + 0.5f * dt * d.w, x + 0.5f * dt * d.x, y + 0.5f * dt * d.y, z + 0.5f * dt * d.z}.normalized();
  }
};

}  // namespace race
