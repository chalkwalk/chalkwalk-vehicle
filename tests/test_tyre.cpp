#include <array>
#include <doctest/doctest.h>
#include "vehicle/Tyre.h"
#include <cmath>
#include <initializer_list>

using namespace race;

static float peakLateral(float grip, float slipRatio, float* atDeg = nullptr) {
  TyreParams p;
  float best = 0;
  for (float a = 0; a <= 15.f; a += 0.1f) {
    const float vx = 20.f, vy = -vx * std::tan(a * float(M_PI) / 180.f);
    const float omega = vx * (1 + slipRatio) / p.radius;
    const float fy = std::fabs(tyreForce(p, vx, vy, omega, p.fz0, grip).fy);
    if (fy > best) { best = fy; if (atDeg) *atDeg = a; }
  }
  return best;
}

TEST_CASE("peak_lateral_near_mu") {
  float at = 0;
  const float mu = peakLateral(1.f, 0.f, &at) / TyreParams{}.fz0;
  MESSAGE("peak lateral μ " << mu << " at " << at << " deg");
  CHECK(mu > 1.05f);
  CHECK(mu < 1.25f);
  CHECK(at > 5.f);
  CHECK(at < 10.f);
}

TEST_CASE("combined_slip_reduces_lateral") {
  TyreParams p;
  const float vx = 20.f, vy = -vx * std::tan(6.f * float(M_PI) / 180.f);
  const float pure = std::fabs(tyreForce(p, vx, vy, vx / p.radius, p.fz0, 1).fy);
  const float comb = std::fabs(tyreForce(p, vx, vy, vx * 1.1f / p.radius, p.fz0, 1).fy);
  MESSAGE("6 deg: pure " << pure << " N, with 10% slip " << comb << " N");
  CHECK(comb < 0.8f * pure);
}

TEST_CASE("grip_scales_force") {
  const float full = peakLateral(1.f, 0.f), half = peakLateral(0.5f, 0.f);
  CHECK(half / full == doctest::Approx(0.5f).epsilon(0.05));
}

TEST_CASE("drive_slip_pushes_forward") {
  TyreParams p;
  const TyreForce f = tyreForce(p, 20.f, 0.f, 20.f * 1.1f / p.radius, p.fz0, 1);
  CHECK(f.fx > 0.9f * p.fz0);
  CHECK(f.slipRatio == doctest::Approx(0.1f).epsilon(0.01));
  const TyreForce b = tyreForce(p, 20.f, 0.f, 0.f, p.fz0, 1);  // locked wheel
  CHECK(b.fx < -0.7f * p.fz0);
  CHECK(b.slipSpeed == doctest::Approx(20.f));
}

TEST_CASE("zero_input_zero_force") {
  const TyreForce f = tyreForce(TyreParams{}, 0, 0, 0, 3500, 1);
  CHECK(std::fabs(f.fx) < 1e-3f);
  CHECK(std::fabs(f.fy) < 1e-3f);
}

TEST_CASE("tyre_slip_angle_at_a_share_of_peak") {
  TyreParams p;
  const float a90 = slipAngleAt(p, 0.9f) * 57.3f, pk = peakSlipAngle(p) * 57.3f;
  MESSAGE("90% of peak lateral force at " << a90 << " deg, peak at " << pk << " deg");
  CHECK(a90 > 3.f); CHECK(a90 < pk);
  CHECK(slipAngleAt(p, 1.f) * 57.3f == doctest::Approx(pk).epsilon(0.01));
}

// the peak is worked out: nowhere on the curve, looked along finely, is there more grip, on any ground
TEST_CASE("the_peak_slip_is_where_the_curve_is_highest") {
  auto grip = [](float B, float C, float E, float x) { const float y = B * x; return std::sin(C * std::atan(y - E * (y - std::atan(y)))); };
  for (float loose = 0.f; loose <= 1.f; loose += 0.05f) {
    const TyreParams p = onSurface(TyreParams{}, loose);
    CAPTURE(loose);
    for (auto [B, C, E, at] : {std::array{p.Bx, p.Cx, p.Ex, peakSlipRatio(p)}, std::array{p.By, p.Cy, p.Ey, peakSlipAngle(p)}}) {
      float best = 0.f, most = -1.f;
      for (int i = 1; i <= 20000; ++i) if (const float g = grip(B, C, E, float(i) * 5e-5f); g > most) { most = g; best = float(i) * 5e-5f; }
      CHECK(grip(B, C, E, at) > most - 1e-6f);
      CHECK(at == doctest::Approx(best).epsilon(0.02));
    }
  }
}

// Past its peak a tyre slides, and sliding friction points straight against the slide
// (Pacejka, Tyre and Vehicle Dynamics, 3rd ed., 4.3.2: the resultant opposes the slip speed at
// large slip). Split by normalised slip alone, a locked, steered wheel pushed the car the wrong way.
TEST_CASE("a_sliding_tyre_pushes_straight_against_its_slide") {
  TyreParams p;
  for (float loose : {0.f, 0.3f, 0.4f, 1.f}) {
    const TyreParams q = onSurface(p, loose);
    for (float deg : {10.f, 20.f, 30.f, 45.f}) {
      const float a = deg * 0.0174533f, v = 18.f;
      // a locked wheel steered left by `a` on a car going straight ahead
      const float vx = v * std::cos(a), vy = -v * std::sin(a);
      const TyreForce f = tyreForce(q, vx, vy, 0.f, 3500.f, 1.f);
      // across the car, + left: nothing (the slide is straight ahead)
      const float across = f.fx * std::sin(a) + f.fy * std::cos(a);
      const float along = f.fx * std::cos(a) - f.fy * std::sin(a);
      CAPTURE(loose); CAPTURE(deg);
      CHECK(along < 0.f);
      CHECK(std::fabs(across) < 0.08f * std::fabs(along));
    }
  }
}
