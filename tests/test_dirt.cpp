// The dirt on a car's body (vehicle/CarDirt.h).
#include "vehicle/CarDirt.h"
#include <doctest/doctest.h>

using namespace race;

namespace {
void drive(CarDirt& d, SurfaceType s, float metres, float wet = 0.f, float v = 25.f) {
  for (float x = 0; x < metres; x += 0.5f)
    for (int i = 0; i < 4; ++i) d.roll(i, s, 0.5f, 0.3f, v, wet);
}
float after(CarDirt d, float seconds, float v) {
  for (float t = 0; t < seconds; t += 0.1f) d.rain(6.f, v, 0.1f);
  return d.soil[2] + d.dust;
}
}  // namespace

TEST_CASE("a_lap_on_tarmac_leaves_a_car_clean_and_a_stage_dusty") {
  CarDirt road, stage, wet;
  drive(road, SurfaceType::Tarmac, 5000.f);
  CHECK_FALSE(road.any());
  drive(stage, SurfaceType::Dirt, 5000.f);
  drive(wet, SurfaceType::Dirt, 5000.f, 1.f);
  CHECK(stage.dust > 0.5f);
  CHECK(wet.soil[2] > stage.soil[2]);  // mud, not dust
  CHECK(wet.dust < 0.01f);
}

TEST_CASE("only_the_wheels_on_the_grass_throw_soil") {
  CarDirt d;
  for (int k = 0; k < 200; ++k) d.roll(1, SurfaceType::Grass, 0.5f, 1.f, 25.f, 0.f);
  CHECK(d.soil[1] > 0.3f);
  CHECK(d.soil[0] == 0.f);
}

TEST_CASE("rain_washes_a_car_gradually_and_faster_at_speed") {
  CarDirt d;
  drive(d, SurfaceType::Gravel, 1000.f);
  const float was = d.soil[2] + d.dust;
  CHECK(after(d, 10.f, 40.f) > 0.9f * was);                    // no sudden change
  CHECK(after(d, 600.f, 40.f) < 0.3f * was);                   // most gone in ten minutes at speed
  CHECK(after(d, 600.f, 0.f) > after(d, 600.f, 40.f) + 0.2f * was);  // parked, slower
  CHECK(after(d, 0.f, 40.f) == doctest::Approx(was));
}
