#include "vehicle/Damage.h"
#include "vehicle/RaceCar.h"
#include <algorithm>
#include <cmath>

namespace race {

float Damage::crushFor(float speed) {
  // Campbell (SAE 740565): b0 ~ 5 mph without lasting damage, then ~1 inch
  // of crush per mph; capped at 0.8 m (a car's crush zone)
  return std::clamp((speed - 2.2f) * 0.057f, 0.f, 0.8f);
}

float Damage::sameAs(const RaceCarSpec& s, float speed, float kilos, float wide) {
  return speed * std::sqrt(std::min(kilos * s.boxSize.y / (s.mass * std::max(wide, 0.01f)), 1.f));
}

void Damage::impact(const RaceCarSpec& s, bool openWheels, V3 at, V3 dir, float speed, float soft) {
  float crush = crushFor(speed) * soft;
  if (crush <= 0.002f) return;
  if (electric_) {
    // the airbags' threshold for belted occupants, ~16 mph (7.2 m/s) into a rigid wall (IIHS); the
    // high voltage goes with them. That it is the same from every side is a prior
    if (crush > crushFor(7.2f)) cutOff_ = true;
    // the battery's armoured floor (priors): a few cm hurts it, more opens the contactors
    if (dir.z > 0.7f && std::fabs(at.x) < 0.45f * s.wheelbase) {
      if (crush > 0.15f) cutOff_ = true;
      if (crush > 0.05f) pack_ = std::min(pack_, 0.5f);
    }
    // the sides: two electric cars crushed 235 and 206 mm on a pole at 32 km/h (NHTSA side pole tests
    // M20234215, M20224210), 0.57 of Campbell's line there. The battery itself stays whole to well past
    // 50 km/h (SAE 2025-01-8730's simulations), so 0.40 m
    if (std::fabs(dir.y) > 0.7f && std::fabs(at.x) < 0.35f * s.wheelbase) {  // (between the wheels)
      crush *= 0.57f;
      if (crush > 0.40f) pack_ = std::min(pack_, 0.5f);
    }
  }
  const float hx = 0.5f * s.boxSize.x, hy = 0.5f * s.boxSize.y;

  // the dent: merged with one close by (the deeper kept, the wider grown),
  // else a new one (when all are used, the shallowest gives way)
  const float radius = std::clamp(0.25f + 0.9f * crush, 0.25f, 0.9f);
  int near = -1;
  for (int i = 0; i < nDents_; ++i)
    if (len(dents_[size_t(i)].at - at) < 0.5f * (dents_[size_t(i)].radius + radius)) { near = i; break; }
  if (near >= 0) {
    Dent& d = dents_[size_t(near)];
    if (crush > d.depth) { d.depth = crush; d.dir = dir; }
    d.radius = std::max(d.radius, radius);
  } else {
    int slot = nDents_ < kMaxDents ? nDents_++ : 0;
    if (nDents_ == kMaxDents && slot == 0)
      for (int i = 1; i < kMaxDents; ++i)
        if (dents_[size_t(i)].depth < dents_[size_t(slot)].depth) slot = i;
    if (nDents_ < kMaxDents || crush > dents_[size_t(slot)].depth) dents_[size_t(slot)] = {at, dir, crush, radius};
  }
  // crumpled panels catch the air: up to ~0.1 m² of cdA for a badly bent car (prior)
  float sum = 0;
  for (int i = 0; i < nDents_; ++i) sum += dents_[size_t(i)].depth;
  drag_ = std::min(0.1f, 0.06f * sum);

  // suspension: a blow within 0.5 m of a wheel's centre (in plan) bends that
  // corner; an open wheel takes the hit on the wheel itself. Toe ~0.25 rad
  // per m of knock (0.1 m: ~1.4 deg), camber ~0.15 rad/m; the corner breaks
  // past 0.12 m of knock (0.05 m for an open-wheel car's carbon wishbones).
  // All priors (A2).
  const float a = s.wheelbase * (1.f - s.frontWeight), b = s.wheelbase - a;
  for (int i = 0; i < 4; ++i) {
    const bool front = i < 2, left = (i % 2) == 0;
    const float tr = front ? s.trackF : s.trackR;
    const V3 wc{front ? a : -b, (left ? 0.5f : -0.5f) * tr, 0.f};
    const float d = std::hypot(at.x - wc.x, at.y - wc.y);
    const float reach = openWheels ? 0.6f : 0.5f;
    if (d > reach) continue;
    const float knock = crush * (1.f - d / reach) * (openWheels ? 1.6f : 1.f);
    // a push from the side swings the wheel's leading edge with it (front)
    // or its trailing edge (rear); a push from ahead or behind toes it out
    const float t = 0.25f * knock * (std::fabs(dir.y) > std::fabs(dir.x) ? (dir.y > 0 ? 1.f : -1.f) * (front ? 1.f : -1.f)
                                                                        : (left ? 1.f : -1.f));
    if (std::fabs(t) > std::fabs(toe_[i])) toe_[i] = std::clamp(t, -0.15f, 0.15f);
    camber_[i] = std::max(camber_[i], std::min(0.15f * knock, 0.1f));
    if (knock > (openWheels ? 0.05f : 0.12f)) broken_[i] = true;
    if (knock > (openWheels ? 0.035f : 0.07f)) flat_[i] = true;  // (the tyre pinched on its rim)
  }

  // aero: the front wing or splitter, the rear wing or spoiler. An open-wheel
  // car's wings are thin carbon on the car's ends: a few cm of crush within
  // 0.5 m of the nose or the tail takes their downforce; a road car's
  // devices go over ~0.3 m (priors)
  const float aeroCrush = openWheels ? 0.04f : 0.3f;
  const float wingsBefore[2] = {frontAero_, rearAero_};
  if (at.x > hx - 0.5f) frontAero_ = std::min(frontAero_, std::max(0.f, 1.f - crush / aeroCrush));
  if (at.x < -hx + 0.5f) rearAero_ = std::min(rearAero_, std::max(0.f, 1.f - crush / aeroCrush));
  // (a wheel-to-wheel touch on an open-wheel car often clips an endplate)
  if (openWheels && std::fabs(at.y) > hy - 0.3f && at.x > hx - 0.9f) frontAero_ = std::min(frontAero_, std::max(0.3f, 1.f - crush / 0.08f));

  const bool wingOff = openWheels && ((wingsBefore[0] >= 0.25f && frontAero_ < 0.25f) || (wingsBefore[1] >= 0.25f && rearAero_ < 0.25f));
  // pieces come off a blow that cracks panels (4 cm of crush: a prior)
  if ((crush > 0.04f || wingOff) && nLoose_ < int(loose_.size())) loose_[size_t(nLoose_++)] = {at, dir * -1.f, crush, wingOff};

  glass(s, at, dir, crush);
  mirrors(s, at, dir, crush);

  // the engine and its cooling: a frontal blow on a front-engined car (or a
  // rear one on a mid-engined car) past ~0.25 m of crush reaches the
  // radiator: power falls to 0.6; past 0.5 m the engine stops (priors)
  const bool midEngine = openWheels || s.frontWeight < 0.47f;
  const float reachEngine = midEngine ? at.x + hx : hx - at.x;  // depth of the blow's spot from that end
  // (an electric car's radiators are in its nose, thin and with no engine behind: 0.15 m, a prior)
  if (electric_ && hx - at.x < 0.6f && -dir.x > 0.5f && crush > 0.15f) coolantLost_ = true;
  if (reachEngine < 0.6f && (midEngine ? dir.x : -dir.x) > 0.5f) {
    if (crush > 0.5f) power_ = 0.f;
    else if (crush > 0.25f) power_ = std::min(power_, 0.6f);
    if (crush > 0.25f && !electric_) coolantLost_ = true;
  }
  // (a mid-engined car's radiators stand in its sides, behind the intakes both models show there)
  if (midEngine && !electric_ && std::fabs(dir.y) > 0.5f && at.x > -1.4f && at.x < 0.45f && crush > 0.25f) {
    power_ = std::min(power_, 0.6f);
    coolantLost_ = true;
  }

  // the airbag: within 30 degrees of straight ahead (the angles FMVSS 208 tests), in a blow that stops the car for
  // good: a petrol car's as hard as stops an engine at that end, an electric car's as opens its contactors
  if (s.airbag && dir.x < -0.866f && hx - at.x < 0.8f && crush > (electric_ ? crushFor(7.2f) : 0.5f)) {
    airbag_ = true;
    if (!electric_) power_ = 0.f;
  }
}

// A touch leaves them (they fold); a blow on the side beside one that bends the door 8 cm, or the roof's edge on the ground, takes it (priors).
void Damage::mirrors(const RaceCarSpec& s, V3 at, V3 dir, float crush) {
  if (crush < 0.08f) return;
  // (they stand 0.11 to 0.27 of the wheelbase ahead of the middle between the axles on the cars here)
  const float x = s.wheelbase * (0.5f - s.frontWeight) + 0.20f * s.wheelbase, y = 0.5f * s.boxSize.y;
  const bool side = std::fabs(dir.y) > 0.6f, roof = dir.z < -0.6f;
  for (int i = 0; i < 2; ++i) {
    const float left = i == 0 ? 1.f : -1.f;
    const bool struck = side ? at.y * left > 0.f && std::fabs(at.x - x) < 0.55f + crush : roof && (at.y * left > -0.2f * y || crush > 0.25f);
    if (!struck || mirrors_[i]) continue;
    mirrors_[i] = true;
    if (nLoose_ < int(loose_.size())) loose_[size_t(nLoose_++)] = {{x, left * y, 0.25f * s.boxSize.z}, {0.f, left, 0.f}, 0.f, false, true};
  }
}

// How much crush breaks what: priors all (no crash figures found for the panes one by one).
void Damage::glass(const RaceCarSpec& s, V3 at, V3 dir, float crush) {
  const float hx = 0.5f * s.boxSize.x, hy = 0.5f * s.boxSize.y;
  const bool side = std::fabs(dir.y) > 0.6f, roof = dir.z < -0.6f;
  if (s.windows) {
    // the front windows end at the pillar behind the driver, a seventh of the wheelbase behind its middle
    const float pillar = s.wheelbase * (0.5f - s.frontWeight) - 0.15f * s.wheelbase, reach = 0.25f + crush;
    auto out = [&](Pane p) { gone_ |= 1 << int(p); };
    if (side && crush > 0.10f) {  // a door's skin and frame bent: its glass stands 10 cm or so inside them
      const bool left = at.y > 0.f;
      if (at.x + reach > pillar && at.x - reach < pillar + 0.36f * s.wheelbase) out(left ? Pane::FrontLeft : Pane::FrontRight);
      if (at.x - reach < pillar && at.x + reach > pillar - 0.30f * s.wheelbase) out(left ? Pane::BackLeft : Pane::BackRight);
    }
    if (roof && crush > 0.10f) {  // the pillars lean: that side's windows first, then all
      if (at.y > -0.2f * hy || crush > 0.25f) { out(Pane::FrontLeft); out(Pane::BackLeft); }
      if (at.y < 0.2f * hy || crush > 0.25f) { out(Pane::FrontRight); out(Pane::BackRight); }
      if (crush > 0.20f) out(Pane::Rear);
    }
    if (dir.x > 0.6f && at.x < -hx + 0.8f && crush > 0.35f) out(Pane::Rear);  // the boot driven up to it
  }
  if (!s.screen) return;
  auto spread = [&](int k, float v, float much) {
    Crack& c = crack_[size_t(k)];
    if (much < c.much + 0.05f) return;
    if (c.much == 0.f) { c.u = std::clamp(0.8f * at.y / hy, -0.8f, 0.8f); c.v = v; }
    c.much = std::min(much, 1.f);
    ++nCracks_;
  };
  if (dir.x < -0.6f && at.x > hx - 0.8f && crush > 0.30f) spread(0, 0.04f, 0.35f + 1.3f * (crush - 0.30f));  // the scuttle pushed back
  if (roof && crush > 0.05f) spread(1, 0.95f, 0.30f + 2.f * (crush - 0.05f));
}

void Damage::landing(const RaceCarSpec& s, int wheel, float speed) {
  // what a corner stands at its stop without bending: about 2 m/s for a road car, more for the
  // stronger struts that come with longer travel, and a rally car's own figure (priors)
  const float over = speed - (s.stopSpeed >= 0.f ? s.stopSpeed : 1.45f + 6.5f * s.travel);
  if (over <= 0.f) return;
  const float side = (wheel % 2) == 0 ? 1.f : -1.f;
  // the strut bends and the wheel toes out, ~1 degree and 2 of camber per m/s over
  if (0.018f * over > std::fabs(toe_[wheel])) toe_[wheel] = side * std::min(0.018f * over, 0.15f);
  camber_[wheel] = std::max(camber_[wheel], std::min(0.035f * over, 0.1f));
  if (over > 1.5f) flat_[wheel] = true;
  if (over > 3.f) broken_[wheel] = true;
}

float Damage::wheelGrip(int wheel) const {
  if (broken_[wheel]) return 0.15f;
  return (flat_[wheel] ? 0.6f : 1.f) * (1.f - 0.6f * std::min(camber_[wheel], 0.1f));  // 0.6 per rad: ~1% per degree
}

float Damage::severity() const {
  float s = 0;
  for (int i = 0; i < 4; ++i) s = std::max(s, broken_[i] ? 1.f : std::max(flat_[i] ? 0.6f : 0.f, std::fabs(toe_[i]) / 0.05f));
  s = std::max(s, 1.f - std::min(frontAero_, rearAero_));
  s = std::max(s, electric_ ? std::max(cutOff_ ? 1.f : coolantLost_ ? 0.5f : 0.f, 1.f - pack_) : 1.f - power_);
  float deepest = 0;
  for (int i = 0; i < nDents_; ++i) deepest = std::max(deepest, dents_[size_t(i)].depth);
  return std::min(1.f, std::max(s, deepest / 0.5f));
}

}  // namespace race
