#include "vehicle/Air.h"

namespace race {

float wakeDeficit(float cdA, bool openWheels, float gap, float aside) {
  // The lead car's drag is momentum taken from the air: the speed missing from its wake, as a share of its own,
  // adds up to CdA / 2 over the wake's section, and twice that with the ground's mirror image. Spread as a bell
  // of width s, and that averaged over the car behind (0.5 m of width's own spread)
  constexpr float kPi = 3.14159265f;
  const float x = std::max(gap, 0.f);
  // it widens as a turbulent wake does, by the cube root of the distance (Tennekes & Lumley, A First Course in
  // Turbulence, ch. 4: 0.41 (theta^2 x)^(1/3)), from half a car's width, and with the wind's own gusts (3%: a prior)
  const float theta2 = cdA / (2.f * kPi);
  const float own = std::cbrt(0.65f * 0.65f * 0.65f + 0.069f * theta2 * x);
  const float s2 = own * own + 0.0009f * x * x + 0.25f;
  // a single-seater's wings throw much of its wake up over the car behind (prior)
  const float met = openWheels ? 0.6f : 1.f;
  return met * cdA / (2.f * kPi * s2) * std::exp(-0.5f * aside * aside / s2);
}

}  // namespace race
