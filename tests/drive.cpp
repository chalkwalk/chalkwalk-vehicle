// The library as another project would use it: a ground of its own, one car, no track. Pulls away, brakes, brakes on snow, meets a wall.
#include "vehicle/RaceCar.h"
#include <cmath>
#include <cstdio>

namespace {
constexpr float kDt = 0.001f;

// a road along x, a wall 10 m to either side of its middle
struct Road : race::Ground {
  race::GroundHit query(float x, float y) const override {
    race::GroundHit h;
    h.s = x;
    h.lateral = y;
    h.inward = {0.f, y > 0.f ? -1.f : 1.f, 0.f};
    if (std::fabs(y) > 10.f) h.type = race::SurfaceType::Wall;
    return h;
  }
  bool walled() const override { return true; }
  float barrier(float) const override { return 10.f; }
};

es::EngineSpec engine() {  // a 2 litre four
  es::EngineSpec e;
  e.layout = es::Layout::Inline; e.cylinders = 4; e.crankPinDeg = {0, 180, 180, 0};
  e.bank = {0, 0, 0, 0}; e.firingOrder = {1, 3, 4, 2};
  e.bore = 0.086f; e.stroke = 0.086f; e.conRod = 0.145f; e.compressionRatio = 10.5f;
  e.redlineRpm = 7000; e.idleRpm = 850; e.inertia = 0.15f;
  return e;
}

es::CarSpec gearbox() {
  es::CarSpec c;
  c.gearRatios = {3.6f, 2.1f, 1.4f, 1.0f, 0.8f}; c.finalDrive = 4.1f;
  return c;
}

float stops(const race::Ground& g) {  // from 20 m/s, m
  race::RaceCar car({}, engine(), gearbox(), g);
  car.reset({0, 0, 0}, 0.f);
  car.setVelocity({20.f, 0, 0});
  race::RaceInput in;
  in.brake = 1.f; in.clutch = 0.f; in.gear = 0;
  const float from = car.pos().x;
  for (int i = 0; i < 20000 && len(car.vel()) > 0.3f; ++i) car.step(in, kDt);
  return car.pos().x - from;
}

int bad = 0;
void check(bool ok, const char* what, float v) { std::printf("%s %s: %.2f\n", ok ? "ok  " : "FAIL", what, double(v)); bad += !ok; }
}  // namespace

int main() {
  const Road road;
  {
    race::RaceCar car({}, engine(), gearbox(), road);
    car.reset({0, 0, 0}, 0.f);
    race::RaceInput in;
    in.throttle = 1.f;
    for (int i = 0; i < 4000; ++i) car.step(in, kDt);
    check(car.vel().x > 8.f && car.vel().x < 30.f, "after 4 s in first gear, m/s", car.vel().x);
    check(std::fabs(car.pos().y) < 0.5f, "off its line, m", car.pos().y);
  }
  const float tarmac = stops(road), snow = stops(race::FlatGround(race::SurfaceType::Snow));
  check(tarmac > 14.f && tarmac < 35.f, "stops from 72 km/h in, m", tarmac);
  check(snow > 1.6f * tarmac, "and on packed snow, m", snow);
  {
    race::RaceCar car({}, engine(), gearbox(), road);
    car.reset({0, 0, 0}, 0.6f);
    car.setVelocity({14.f * std::cos(0.6f), 14.f * std::sin(0.6f), 0});
    race::RaceInput in;
    in.clutch = 0.f; in.gear = 0;
    float most = 0.f, hit = 0.f;
    for (int i = 0; i < 4000; ++i) { car.step(in, kDt); most = std::fmax(most, car.pos().y); hit = std::fmax(hit, car.blow().speed); }
    check(most > 7.f && most < 10.f, "furthest towards a wall 10 m off, m", most);
    check(hit > 5.f && hit < 9.f, "struck it at, m/s", hit);  // (14 sin 0.6 = 7.9 across the road, less what the tyres took)
  }
  return bad ? 1 : 0;
}
