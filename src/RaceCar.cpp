#include "vehicle/RaceCar.h"
#include "vehicle/Ruts.h"
#include <algorithm>
#include <cmath>

namespace race {
namespace {
constexpr float kTread = 0.24f;  // m, the width of a rut
constexpr float kG = 9.81f, kRho = 1.2f, kAtm = 101325.f;
constexpr float kAbsTarget = 0.95f;  // the slip ABS holds, as a share of the tyre's peak slip
constexpr float kFlatDrop = 0.05f;   // how much lower a flat tyre stands, m (a prior: most of a low sidewall)
constexpr float kHardRoll = 0.015f;  // rolling resistance of the tyre itself (hard ground)
// creeping with the feet off the pedals: the push in first gear, over the weight (rolling takes 0.015 of it); how
// fast the clutch comes up; the pedal that opens it again; and where an electric car's push ends. All priors
// The motors' share of the braking asked for, that being x times what they can do: all of it up to 0.7 of their most, then the discs come in by degrees
// before the motors have run out, not at a stroke (the owner's; the 0.7 is a prior)
float blended(float x) {
  constexpr float kFrom = 0.7f;
  return x <= kFrom ? 1.f : (kFrom + (1.f - kFrom) * (1.f - std::exp(-(x - kFrom) / (1.f - kFrom)))) / x;
}
constexpr float kCreepG = 0.06f, kCreepRise = 0.8f, kCreepBrake = 0.15f, kEvCreepMs = 2.f;
constexpr float kRadToRpm = 60.f / (2.f * 3.14159265f);
float clampf(float x, float a, float b) { return std::min(std::max(x, a), b); }
float sgn(float x) { return x > 0 ? 1.f : (x < 0 ? -1.f : 0.f); }
}  // namespace

namespace {
// what any team would change for the place: a single-seater stands higher where a banking presses it into the road
// (25 mm: a prior, enough that its plank only brushes the speedway's)
RaceCarSpec raisedFor(RaceCarSpec s, const Ground& t) {
  if (s.openWheels && s.clearanceRear >= 0.f && t.banked()) {
    s.raise(0.025f);
  }
  return s;
}
}  // namespace

RaceCar::RaceCar(const RaceCarSpec& given, const es::EngineSpec& e, const es::CarSpec& box, const Ground& t,
                 const es::TurboSpec& turbo)
    : spec_(raisedFor(given, t)), engineSpec_(e), box_(box), ground_(&t), core_(e) {
  const RaceCarSpec& s = spec_;
  const float m = s.mass;
  bias_ = s.brakeBiasFront >= 0.f ? s.brakeBiasFront : clampf(s.frontWeight + s.cgHeight / s.wheelbase, 0.5f, 0.85f);
  tyreRear_ = s.tyre;
  tyreRear_.fz0 *= s.rearWidthRatio;
  tyreRear_.mu *= s.rearGrip;
  if (s.rearCx > 0.f) tyreRear_.Cx = s.rearCx;
  if (s.rearCy > 0.f) tyreRear_.Cy = s.rearCy;
  kpF_ = std::max(peakSlipRatio(s.tyre), 0.05f);
  tanApF_ = std::max(std::tan(peakSlipAngle(s.tyre)), 0.05f);
  kpR_ = std::max(peakSlipRatio(tyreRear_), 0.05f);
  tanApR_ = std::max(std::tan(peakSlipAngle(tyreRear_)), 0.05f);
  const V3 b = s.boxSize;
  inertia_ = V3{b.y * b.y + b.z * b.z, b.x * b.x + b.z * b.z, b.x * b.x + b.y * b.y} * (0.8f * m / 12.f);
  // the clutch holds the boosted torque with margin, as in es::Vehicle
  clutchCap_ = 1.5f * core_.peakTorque() * (turbo.fitted ? 1.f + std::max(turbo.wastegateBoostPa, 0.f) / kAtm : 1.f);
  // full-load brake power: bmep less friction mean pressure (EngineCore's)
  for (float r = e.idleRpm, best = 0.f; r <= e.redlineRpm; r += 25.f) {
    const float p = (es::blown(e, r).fill * core_.wotBmep(r) - es::blown(e, r).pressurePa * 2.f * e.supercharger.displacement * e.supercharger.ratio / (0.9f * es::displacement(e)) - (0.02f + 1.5e-5f * r) * 1e6f) * r;
    if (p > best) { best = p; peakPowerRpm_ = r; }
    peakPowerW_ = best;
  }
  peakPowerW_ *= es::displacement(e) / 120.f * (turbo.fitted ? 1.f + std::max(turbo.wastegateBoostPa, 0.f) / kAtm : 1.f);
  if (e.motor.fitted) peakPowerW_ = e.motor.peakPowerW;
  if (e.motor.fitted) peakPowerRpm_ = e.redlineRpm;  // (constant power from the base speed up: no shift zone)

  const float a = s.wheelbase * (1.f - s.frontWeight);  // CoM to front axle
  const float bR = s.wheelbase - a;
  const float r = s.tyre.radius;
  cMax_ = 0;
  mu_ = s.unsprung * m;
  for (int i = 0; i < 4; ++i) {
    const bool front = i < 2;
    // (the springs carry the body, not the wheels)
    const float mc = m * (front ? s.frontWeight : 1.f - s.frontWeight) * 0.5f - mu_;
    const float wn = 2.f * 3.14159265f * (front ? s.rideFreqF : s.rideFreqR);
    k_[i] = mc * wn * wn;
    c_[i] = 2.f * s.dampRatio * std::sqrt(k_[i] * mc);
    const float heaveAx = front ? s.heaveF : s.heaveR;
    c0_[i] = mc * kG / (k_[i] + 0.5f * heaveAx);
    tyreRest_[i] = (mc + mu_) * kG / s.tyreSpring;
  }
  // free length: static compression plus the bump travel; hardpoints sit so the
  // CoM is at cgHeight with the springs at static compression
  for (int i = 0; i < 4; ++i) {
    const bool front = i < 2, left = (i % 2) == 0;
    const float tr = front ? s.trackF : s.trackR;
    cMax_ = std::max(cMax_, c0_[i] + s.travel);
    hp_[i] = {front ? a : -bR, (left ? 0.5f : -0.5f) * tr, 0.f};
  }
  for (int i = 0; i < 4; ++i) hp_[i].z = -s.cgHeight + r + (cMax_ - c0_[i]);

  switch (s.drive) {
    case Drive::Rear: drive_[2] = drive_[3] = 0.5f; break;
    case Drive::Front: drive_[0] = drive_[1] = 0.5f; break;
    case Drive::All:
      drive_[0] = drive_[1] = 0.5f * s.awdFrontSplit;
      drive_[2] = drive_[3] = 0.5f * (1.f - s.awdFrontSplit);
      break;
  }
  damage_.setElectric(electric());
  reset({0, 0, 0}, 0);
}


void RaceCar::reset(V3 g, float heading) {
  // on the slope: pitched to the ground under the axles, so a long car on a
  // hill starts with neither end dug in (a level reset put a 3.6 m wheelbase's
  // front wheels 0.18 m into a 10% grade, and threw the car up)
  const float c = std::cos(heading), sn = std::sin(heading);
  const float lf = spec_.wheelbase * (1.f - spec_.frontWeight), lr = spec_.wheelbase * spec_.frontWeight;
  const float hf = ground_->query(g.x + c * lf, g.y + sn * lf).height, hr = ground_->query(g.x - c * lr, g.y - sn * lr).height;
  const float pitch = std::atan2(hf - hr, lf + lr);
  const float hMid = hr + (hf - hr) * lr / (lf + lr);
  // and leaned to its cross-fall (a banked grid)
  const float y = 0.5f * spec_.trackF;
  const float hl = ground_->query(g.x - sn * y, g.y + c * y).height, hR = ground_->query(g.x + sn * y, g.y - c * y).height;
  const float lean = std::atan2(hl - hR, 2.f * y);
  rot_ = Quat::axisAngle({0, 0, 1}, heading).mul(Quat::axisAngle({0, 1, 0}, -pitch)).mul(Quat::axisAngle({1, 0, 0}, lean));
  pos_ = V3{g.x, g.y, hMid} + rot_.rotate({0, 0, 1}) * spec_.cgHeight;
  if (ground_->rough()) {
    // on an obstacle no wheel starts inside the ground (one 0.3 m in it was thrown at its stop, and broke): set down from where all four clear it
    float in = 0.f;
    for (int i = 0; i < 4; ++i) {
      const V3 foot = pos_ + rot_.rotate({hp_[i].x, hp_[i].y, -spec_.cgHeight});
      in = std::max(in, ground_->query(foot.x, foot.y).height - foot.z);
    }
    pos_.z += in;
  }
  loadShare_ = 1.f;
  cue_ = {};
  heard_ = 0.f;
  aero_.reset(GroundAero::still(spec_));
  bankSin_ = -std::sin(lean);
  vel_ = angVel_ = {0, 0, 0};
  for (int i = 0; i < 4; ++i) {
    w_[i] = WheelState{};
    w_[i].compression = susp_[i] = c0_[i];
    wheelV_[i] = 0.f;
    w_[i].brakeTempC = spec_.carbonBrakes ? 350.f : 40.f;
    w_[i].heat.fit(spec_.heat);
    fyApplied_[i] = 0;
    stickX_[i] = stickY_[i] = 0.f;
    fxFilt_[i] = 0.f;
  }
  slipDrag_ = slipDfF_ = slipDfR_ = 1.f;
  sideCdA_ = 0.f;
  core_.reset();
  omegaE_ = engineSpec_.idleRpm / kRadToRpm;
  locked_ = false;
  gear_ = 0;
  throttle_ = 0;
  tcCut_ = tcOut_ = 1;
  centreF_ = 0;
  // (nothing of the last run left over: a half-made shift, an open clutch, ABS part way through)
  shiftT_ = autoClutch_ = creep_ = 0.f;
  launching_ = walled_ = bodyDown_ = false;
  struckN_ = 0;
  hooked_ = false;
  ropePull_ = 0.f;
  drownT_ = gulp_ = flood_ = 0.f;
  for (float& d : drip_) d = 0.f;
  bodyPts_ = 0;
  for (bool& b : atStop_) b = false;
  effSign_ = 1.f;
  for (float& k : absK_) k = 1.f;
}

void RaceCar::struckBy(V3 at, float speed, float kilos, float wide) {
  if (!damageOn) return;
  const V3 v = rot_.toMat3().transpose().mul(vel_);
  // (it is met going the car's way: ahead, or behind when backing)
  const float way = v.x >= 0.f ? 1.f : -1.f, hx = 0.5f * spec_.boxSize.x, hy = 0.5f * spec_.boxSize.y;
  V3 on = rot_.toMat3().transpose().mul(at - pos_);
  on.x = way * hx;
  on.y = std::clamp(on.y, -hy, hy);
  damage_.impact(spec_, spec_.openWheels, on, {-way, 0.f, 0.f}, Damage::sameAs(spec_, speed, kilos, wide));
}

bool RaceCar::anchorAhead(const Ground& t, V3& out) const {
  const V3 from = ropeFrom(), fwd = rot_.rotate({1, 0, 0});
  const Obstacle* best = nullptr;
  float least = 1e9f;
  for (const Obstacle& o : t.obstacles()) {
    if (o.soft < 1.f || o.r < 0.12f) continue;  // (a trunk that holds: a prior)
    const V3 to{o.x - from.x, o.y - from.y, 0.f};
    const float d = len(to), ahead = dot(to, fwd) / std::max(d, 0.1f);
    if (d < 4.f || d > 28.f || ahead < 0.55f) continue;  // (a 28 m rope)
    const float cost = 60.f * std::sqrt(std::max(1.f - ahead * ahead, 0.f)) - d;  // (as straight ahead as may be, and far: one to the side drags the car off the trail)
    if (cost < least) { least = cost; best = &o; }
  }
  if (!best) return false;
  V3 at{best->x, best->y, 0.f};
  at.z = t.query(at.x, at.y).height + 0.6f;
  out = at + norm(V3{from.x - at.x, from.y - at.y, 0.f}) * best->r;
  return true;
}

bool RaceCar::hook(V3 anchor) {
  if (spec_.winchN <= 0.f) return false;
  anchor_ = anchor;
  hooked_ = true;
  ropeOut_ = len(anchor - ropeFrom()) + 0.05f;
  ropePull_ = 0.f;
  return true;
}

void RaceCar::addPressure(float bar) {
  spec_.pressureAdjF = clampf(spec_.pressureAdjF + bar, std::max(kLetDown, 0.6f - spec_.pressure.coldBar), kPumpUp);
  spec_.pressureAdjR = clampf(spec_.pressureAdjR + bar, std::max(kLetDown, 0.6f - spec_.pressure.coldBar), kPumpUp);
}

void RaceCar::setVelocity(V3 v) {
  vel_ = v;
  for (float& u : wheelV_) u = dot(v, rot_.rotate({0, 0, 1}));
  const float vx = dot(v, rot_.rotate({1, 0, 0}));
  for (auto& w : w_) w.omega = vx / spec_.tyre.radius;
}

float RaceCar::ratio(int g) const {
  const float low = low_ ? spec_.lowRange : 1.f;
  if (g == -1) return -spec_.reverseRatio * box_.finalDrive * low;
  if (g <= 0 || g > int(box_.gearRatios.size())) return 0.f;
  return box_.gearRatios[g - 1] * box_.finalDrive * low;
}

float RaceCar::topSpeedMs() const {
  const int top = int(box_.gearRatios.size());
  const float geared = redlineRpm() / kRadToRpm / std::max(ratio(top), 0.1f) * spec_.tyre.radius;
  // (0.9 through the gears; the tyres roll with 1.3% of the weight: textbook figures, for a dial only)
  float v = 5.f;
  while (v < geared && 0.9f * peakPowerW_ > (0.5f * 1.2f * spec_.cdA * v * v + 0.013f * spec_.mass * 9.81f) * v) v += 0.5f;
  return std::min(v, geared);
}

float RaceCar::engineRpm() const { return omegaE_ * kRadToRpm; }

float RaceCar::frontTravelAngle() const {
  const M3 R = rot_.toMat3();
  const V3 front = pos_ + R.col(0) * (spec_.wheelbase * (1.f - spec_.frontWeight));
  const V3 v = vel_ + cross(angVel_, front - pos_);
  const float vx = dot(v, R.col(0)), vy = dot(v, R.col(1));
  if (vx * vx + vy * vy < 1.f) return 0.f;
  return std::atan2(vy, std::fabs(vx));
}

float RaceCar::steerCentre() const {
  // the body's slip angle at the CoM (not the front axle's travel angle: its
  // yaw-rate part, a·r/v, is what damps the front axle's yaw; cancelling it
  // turns the car into a pendulum hung from the front)
  const float sp = std::sqrt(dot(vel_, vel_));
  const float fade = clampf((sp - 3.f) / 5.f, 0.f, 1.f);
  if (sp < 1.f) return 0.f;
  const M3 R = rot_.toMat3();
  const float vx = dot(vel_, R.col(0)), vy = dot(vel_, R.col(1));
  // counter-steer assist only in a slide: 70% of the body slip beyond 3°.
  // Steering by all of it (with any lag) over-corrects into a tank-slapper;
  // below 3° the car's own understeer margin keeps it straight.
  // (its rate: the way the car goes turning, less the car itself turning)
  const float rate = spec_.slideLead > 0.f ? dot(slideAcc_, V3{-vel_.y, vel_.x, 0.f}) / std::max(sp * sp, 9.f) - angVel_.z : 0.f;
  const float beta = std::atan2(vy, std::fabs(vx)) + spec_.slideLead * clampf(rate, -3.f, 3.f), dead = 0.052f;
  const float slide = beta > dead ? beta - dead : beta < -dead ? beta + dead : 0.f;
  return clampf(fade * spec_.steerAidShare * slide / (spec_.maxSteerDeg * 3.14159265f / 180.f), -1.f, 1.f);
}

void RaceCar::rubbed(V3 at, V3 vel, V3 out, float force, float dt) {
  const float watts = force * len(vel);
  rub_.joules += watts * dt;
  if (watts > rubMost_) { rubMost_ = watts; rub_.at = at; rub_.vel = vel; rub_.out = out; }
}

void RaceCar::impact(V3 atWorld, V3 dirWorld, float speed, float soft) {
  if (sinceBlow_ > 0.02f || speed * soft > blow_.speed * blow_.soft) {
    ++blow_.count;
    blow_.speed = speed;
    blow_.soft = soft;
    sinceBlow_ = 0.f;
  }
  if (!damageOn) return;
  const M3 Rt = rot_.toMat3().transpose();
  damage_.impact(spec_, spec_.openWheels, Rt.mul(atWorld - pos_), norm(Rt.mul(dirWorld)), speed, soft);
}

float RaceCar::gripAccel(float v, float grip) const {
  // (the downforce left after any damage to the wings)
  const float fs = spec_.aeroFront < 0.f ? spec_.frontWeight : spec_.aeroFront;
  const GroundAero::Share at = GroundAero::still(spec_);  // (at the height it is set up to)
  float share = fs * damage_.frontAero() + (1.f - fs) * damage_.rearAero();
  if (spec_.openWheels) {
    // (a wing gone, it corners as the end that lost it can, whatever the floor still gives the other)
    const float f = GroundAero::front(at, 1.f, 1.f), r = GroundAero::rear(at, 1.f, 1.f), wf = damage_.frontAero(), wr = damage_.rearAero();
    share = (f + r) * std::max(std::min({GroundAero::front(at, wf, wr) / f, GroundAero::rear(at, wf, wr) / r, 1.f}), 0.f);
  }
  const float clA = spec_.clA * share;
  const float lift = 0.5f * kRho * clA * v * v / (spec_.mass * kG);
  return spec_.tyre.mu * grip * kG * (1.f + std::max(lift, 0.f));
}

float RaceCar::cornerAccel(float v, float grip, float side) const {
  return std::max(gripAccel(v, grip) * loadShare_ + kG * bankSin_ * (side < 0.f ? -1.f : 1.f), 0.2f * gripAccel(v, grip));
}

float RaceCar::steerFor(float driver) const {
  const float maxSteer = spec_.maxSteerDeg * 3.14159265f / 180.f;
  const float sp = std::sqrt(dot(vel_, vel_));
  const float fade = clampf((sp - 3.f) / 5.f, 0.f, 1.f);
  // full input at speed: the steer of the limit corner, the geometry L·κ
  // (κ the tightest curvature 85% of the tyre's μ allows: 0.85·μ·g/v²) plus
  // the front tyres' slip at 85% of their peak force
  const float use = 0.85f;  // share of the tyres' grip full input asks for
  const float kappa = use * cornerAccel(sp, 1.f, driver) / std::max(sp * sp, 1.f);
  // (plus what the steering compliance takes back at that cornering force)
  const float comply = spec_.complianceDegPerG * 3.14159265f / 180.f * use * gripAccel(sp) * loadShare_ / kG;
  // (on a loose surface the tyres' grip comes at more slip: Tyre.h onSurface)
  const float loose = 0.5f * (w_[0].ground.loose + w_[1].ground.loose);
  const float slow = steerLimit(sp), fast = std::min((slipAngleAt(onSurface(spec_.tyre, loose), use) + spec_.wheelbase * kappa + comply) / maxSteer, 1.f);
  float lim = slow + (fast - slow) * fade;
  if (spec_.slideReach > 1.f) {  // (sliding, a drifting driver's hands go further: all of it by 15 degrees)
    const M3 R = rot_.toMat3();
    const float beta = std::fabs(std::atan2(dot(vel_, R.col(1)), std::fabs(dot(vel_, R.col(0)))));
    lim = std::min(lim * (1.f + (spec_.slideReach - 1.f) * fade * clampf((beta - 0.09f) / 0.17f, 0.f, 1.f)), 1.f);
  }
  return clampf(centreF_ + clampf(driver, -1.f, 1.f) * lim, -1.f, 1.f);
}

float RaceCar::speedMs() const { return dot(vel_, rot_.rotate({1, 0, 0})); }

void RaceCar::step(const RaceInput& in, float dt, float aheadPa) {
  sinceBlow_ += dt;
  // (regeneration lights them too: it must above 1.3 m/s2 and may not below 0.7, UN R13-H)
  const float regenMs2 = electric() && gear_ != 0 && speedMs() > 0.5f ? -eng_.torqueNm * std::fabs(gearRatio(gear_)) / (spec_.tyre.radius * spec_.mass) : 0.f;
  brakeLight_ = in.brake > 0.05f || regenMs2 > (brakeLight_ ? 1.0f : 1.3f) || hold_ > 0.5f;
  blow_.scrape = 0.f;
  blow_.bag = damage_.airbag();
  blow_.panes = uint8_t(damage_.panesOut());
  blow_.cracks = uint8_t(damage_.cracks());
  blow_.steam = damage_.coolantLost() && !electric() ? std::max(blow_.steam, 0.f) + dt : -1.f;  // (an electric car's never boils)
  const bool abs = in.abs && spec_.absFitted;  // (none fitted: the driver modulates the brakes)
  const RaceCarSpec& s = spec_;
  const M3 R = rot_.toMat3();
  const V3 up = R.col(2), fwdB = R.col(0);
  const float rWheel = s.tyre.radius;

  // --- gearbox (an automated manual): refuses a downshift that would over-rev
  //     the engine, and reverse while rolling forwards (and a forward gear while
  //     rolling back); each change opens the clutch, matches the engine's speed
  //     to the new gear (blip or cut) and closes the clutch again ---
  // (electric: geared straight to the wheels, no clutch to work)
  // an electric car's axles have a motor each: one whose driveshaft is out leaves the work to the other
  const bool ev = electric();
  float share = 1.f;  // of the motors' torque and power, still in use
  if (ev) {
    const float f = damage_.axleDrives(0) && s.drive != Drive::Rear ? s.awdFrontSplit : 0.f, r = damage_.axleDrives(1) ? 1.f - s.awdFrontSplit : 0.f;
    share = f + r;
    const float ff = share > 0.f ? f / share : s.awdFrontSplit;  // (none: the motors turn unpowered)
    drive_[0] = drive_[1] = 0.5f * ff;
    drive_[2] = drive_[3] = 0.5f * (1.f - ff);
  }
  float wIn = 0;  // differential input speed (wheel side)
  for (int i = 0; i < 4; ++i) wIn += drive_[i] * w_[i].omega;
  {
    int want = std::clamp(in.gear, -1, int(box_.gearRatios.size()));
    if (want > 0 && want < gear_ && std::fabs(wIn) * ratio(want) * kRadToRpm > 1.02f * engineSpec_.redlineRpm)
      want = gear_;
    if (want == -1 && speedMs() > 1.5f) want = std::max(gear_, 0);
    if (want > 0 && speedMs() < -1.5f) want = std::min(gear_, 0);
    if (want != gear_) {
      cue_.on = want != 0 && gear_ != 0 && !ev;  // (until the engine turns as fast as the new gear asks)
      cue_.cut = false;
      cue_.throttle = throttle_;
      cue_.up = std::fabs(ratio(want)) < std::fabs(ratio(gear_));
      gear_ = want;
      locked_ = false;
      shiftT_ = kShiftTime;
    }
  }
  // the transfer box, whose ranges have no synchromesh: at walking pace only
  if (const bool low = in.low && spec_.lowRange > 0.f; low != low_ && std::fabs(speedMs()) < 1.5f) {
    low_ = low;
    locked_ = false;
    shiftT_ = kShiftTime;
  }
  const float G = ratio(gear_);
  shiftT_ = std::max(shiftT_ - dt, 0.f);
  const bool shifting = shiftT_ > 0.f && G != 0.f;
  // clutch during a shift: open for the first 70 ms, then closing to the end
  const float shiftClutch = shiftT_ <= 0.f ? 1.f : clampf((kShiftTime - shiftT_ - 0.07f) / (kShiftTime - 0.07f), 0.f, 1.f);
  // traction control: engine torque is cut (ignition cut/retard, as real systems
  // do: the throttle's manifold lag is too slow) while a driven tyre spins past
  // its peak slip ratio, or while it is past 80% of its combined grip (slip
  // ratio and slip angle, each against its peak, on the friction ellipse) with
  // drive adding to it: in a corner the drive is cut before it takes the
  // tyre's sideways grip, the power oversteer real systems guard against
  if (in.tractionControl) {
    float over = -1.f;  // how far past its allowance the worst driven tyre is (negative: within)
    for (int i = 0; i < 4; ++i) {
      if (drive_[i] <= 0.f || !w_[i].grounded) continue;
      // each tyre against its peaks on the surface under it (a loose surface's lie further out)
      const TyreParams tp = onSurface(i < 2 ? s.tyre : tyreRear_, w_[i].ground.loose);
      const float kp = peakSlipRatio(tp), tanAp = std::tan(peakSlipAngle(tp));
      const float k = (G < 0.f ? -1.f : 1.f) * w_[i].f.slipRatio;
      const float comb = std::hypot(k / kp, std::tan(w_[i].f.slipAngle) / tanAp);
      // slip speed: the tread's over the ground's, along the drive (so a car
      // rolling back against its gear counts as slipping, not gripping). Its
      // peak at walking pace is that of the slip taken against 3 m/s (Tyre.cpp)
      const float spin = (G < 0.f ? -1.f : 1.f) * (w_[i].omega * rWheel - speedMs());
      const float allow = std::max(0.8f * kp * std::max(std::fabs(speedMs()), 3.f), 0.3f);
      if (s.drift) {  // (set up to slide: it only keeps the wheels from running away, as road cars' drift modes do)
        const float road = std::hypot(vel_.x, vel_.y), most = std::max(s.driftSpin * road, 3.f);
        over = std::max(over, ((G < 0.f ? -1.f : 1.f) * w_[i].omega * rWheel - road - most) / most);
        continue;
      }
      over = std::max(over, (spin - allow) / allow);
      if (k > 0.02f && speedMs() > 8.f) over = std::max(over, (comb - 0.8f) / 0.2f);
    }
    // modulated, not on/off, both ways: the cut deepens with the excess and
    // eases as the slip nears its allowance from below, so it settles at the
    // torque the tyres can use. (On/off it left the car stuck in gravel in
    // 1st; easing at a fixed rate, it swung between no drive and wheelspin and
    // could not hold a car on a 40% hill.)
    tcCut_ = clampf(tcCut_ - clampf(6.f * over, -4.f, 20.f) * dt, 0.f, 1.f);
    // (and at once in proportion, or the slow part alone hunts)
    tcOut_ = clampf(tcCut_ - 0.25f * clampf(over, -1.f, 2.f), 0.f, 1.f);
  } else {
    tcCut_ = tcOut_ = 1.f;
  }
  throttle_ = clampf(in.throttle, 0.f, 1.f);
  if (s.slideLead > 0.f) {
    slideAcc_ = slideAcc_ + ((vel_ - slideVel_) * (1.f / dt) - slideAcc_) * std::min(dt / 0.05f, 1.f);
    slideVel_ = vel_;
  }
  centreF_ += (steerCentre() - centreF_) * std::min(dt / std::max(s.steerAidLag, 1e-3f), 1.f);

  // --- automatic anti-stall clutch: slips while the car is too slow for idle ---
  // (judged by road speed: spinning wheels must not read as the car moving)
  float autoClutch = 1.f;
  launching_ = false;
  if (G != 0.f && !ev) {
    const float idle = engineSpec_.idleRpm;
    // (signed: rolling against the gear's direction counts as too slow)
    const float wheelRpm = std::max(speedMs() * G, 0.f) / rWheel * kRadToRpm;
    // a launch: the clutch slips to hold the revs up with the throttle, as a
    // driver does, until the wheels turn the engine at the launch revs (not
    // just above idle: locking at 1200 rpm left the engine bogged on grass
    // and gravel, where it pulls too little that low). It bites from 300 rpm
    // above idle, fully by the launch revs, so a cut by traction control
    // (which drops the revs) slackens it but cannot open it.
    const float launch = idle + 2200.f * throttle_;
    if (wheelRpm < std::max(idle + 400.f, throttle_ > 0.05f ? launch - 200.f : 0.f)) {
      // (scaled to the engine: at the launch revs the clutch passes the peak
      // torque, not its own capacity, or it drags the engine down to where its
      // capacity times the bite matches the engine, ~1900 rpm, and bogs it)
      const float bite = clampf((engineRpm() - idle - 300.f) / std::max(launch - idle - 300.f, 300.f), 0.f, 4.f) *
                         std::min(core_.peakTorque() / clutchCap_, 1.f);
      // while it slips, traction control eases the clutch rather than cutting
      // the engine (whose revs would fall below the bite and open it)
      autoClutch = throttle_ > 0.05f ? std::min(bite, 1.f) : clampf((wheelRpm - idle) / 400.f, 0.f, 1.f);
      launching_ = throttle_ > 0.05f;
    }
  }
  // creeping: with the brakes off, the clutch is let up just enough for the idling engine to nudge
  // the car along until the wheels turn as fast as it does (Ford's twin-clutch boxes: US 8260513).
  // Either brake opens it again, and so does an engine pulled down towards a stall
  {
    const bool may = s.creeps && gear_ != 0 && shiftT_ <= 0.f && damage_.power() > 0.f && drownT_ <= 0.f && !(ev && in.regen >= kOnePedal);
    const float foot = 1.f - clampf(std::max(in.brake, in.handbrake) / kCreepBrake, 0.f, 1.f);
    creep_ = may ? std::min(foot, creep_ + dt / kCreepRise) : 0.f;
  }
  // (the clutch's torque is the same in every gear: a high one pushes less, low range more)
  const float creepNm = kCreepG * s.mass * kG * rWheel / (box_.gearRatios[0] * box_.finalDrive * s.driveEff);
  if (G != 0.f && !ev && autoClutch < 1.f)
    autoClutch = std::max(autoClutch, creep_ * creepNm / clutchCap_ * clampf((engineRpm() / engineSpec_.idleRpm - 0.7f) / 0.2f, 0.f, 1.f));
  // an automated gearbox opens its clutch while ABS is working off the
  // throttle (as automated manuals and twin-clutch boxes do): the engine's
  // drag and inertia, through an open diff, otherwise lock a corner's
  // unloaded inner wheel whatever ABS does with its brake
  if (abs && throttle_ < 0.05f && G != 0.f && !ev) {
    bool absWorking = false;
    for (int i = 0; i < 4; ++i) absWorking = absWorking || absK_[i] < 0.95f;
    if (absWorking) { autoClutch = 0.f; locked_ = false; }
  }
  // the wheels would drag the engine below half idle: let go at once
  // (only a locked clutch drags; a slipping one bites by engine speed)
  if (G != 0.f && !ev && locked_ && wIn * G * kRadToRpm < 0.5f * engineSpec_.idleRpm) {
    locked_ = false;
    if (throttle_ < 0.05f) autoClutch_ = autoClutch = 0.f;  // (and creep lets it up again)
  }
  // the actuator closes over ~0.3 s and opens at once
  autoClutch_ = autoClutch > autoClutch_ ? std::min(autoClutch, autoClutch_ + 3.f * dt) : autoClutch;
  // (traction control's easing is not held to the actuator's closing rate:
  // that let it open at once and close slowly, and so sit mostly open)
  if (s.drift && in.handbrake > 0.1f) { autoClutch_ = 0.f; locked_ = false; }
  clutchEff_ = clampf(in.clutch, 0.f, 1.f) * autoClutch_ * shiftClutch * (launching_ ? tcOut_ : 1.f);
  const float cap = G != 0.f ? clutchEff_ * clutchCap_ : 0.f;

  // --- suspension and contact ---
  // the wheels ride on their own (below), so along its up axis the body moves as the sprung mass
  // alone; across it the car's whole mass moves together
  const float sprung = s.mass - 4.f * mu_;
  V3 force = V3{0, 0, -s.mass * kG} + up * (4.f * mu_ * kG * up.z);
  V3 torque{0, 0, 0};
  // steering compliance (RaceCarSpec::complianceDegPerG), from the front
  // tyres' lateral force on the last step (bushing/rack compliance under Fy;
  // self-aligning torque mz is exposed separately via alignTorqueNm())
  const float frontAxleLoad = s.mass * 9.81f * s.frontWeight;
  const float fyFront = w_[0].f.fy + w_[1].f.fy;
  const float steer = clampf(in.steer, -1.f, 1.f) * s.maxSteerDeg * 3.14159265f / 180.f -
                      s.complianceDegPerG * 3.14159265f / 180.f * fyFront / frontAxleLoad;
  // (the rubber gives between the rack and the wheels: the driver's hands don't feel it move)
  const float rack = clampf(in.steer, -1.f, 1.f) * s.maxSteerDeg * 3.14159265f / 180.f;
  rackSpeed_ += ((rack - rack_) / dt - rackSpeed_) * std::min(dt / 0.05f, 1.f);
  rack_ = rack;
  float comp[4], squash[4], squashV[4], level[4];  // (level: the height water or mud stands at by each wheel)
  PressureEffect pe[4];
  for (int i = 0; i < 4; ++i) {
    WheelState& w = w_[i];
    w.pressureBar = damage_.flat(i) ? 0.f : hotBar(s.pressure.coldBar + (i < 2 ? s.pressureAdjF : s.pressureAdjR), w.heat.carcassC);
    w.pressureOff = damage_.flat(i) ? 0.f : w.pressureBar / designBar(s.pressure) - 1.f;  // (a flat's effects are Damage's)
    pe[i] = pressureEffect(w.pressureOff);
  }
  V3 cp[4], nrm[4];
  for (int i = 0; i < 4; ++i) {
    WheelState& w = w_[i];
    const V3 hpW = pos_ + R.mul(hp_[i]);
    // along the suspension axis (body −Z) to the ground: two fixed-point passes
    float d = 0;
    auto ground = [&](float x, float y) { GroundHit q = ground_->query(x, y); if (ruts_) ruts_->apply(q, x, y, ground_->rough()); return q; };
    GroundHit h = ground(hpW.x, hpW.y);
    for (int it = 0; it < 2; ++it) {
      d = (hpW.z - h.height) / std::max(up.z, 0.2f);
      const V3 g = hpW - up * d;
      h = ground(g.x, g.y);
    }
    // a 4x4 course's edges and stones are met by the tyre's round front before its foot: the point of its circle that the
    // ground reaches first, and pushed on from there, toward its middle
    if (ground_->rough()) {
      const V3 fwd = R.col(0), under = {hpW.x - up.x * d, hpW.y - up.y * d, 0.f};
      float most = h.height;
      GroundHit first = h;
      for (float k : {-0.85f, -0.65f, -0.45f, -0.22f, 0.22f, 0.45f, 0.65f, 0.85f}) {
        const GroundHit q = ground(under.x + fwd.x * k * rWheel, under.y + fwd.y * k * rWheel);
        const float flat = std::sqrt(1.f - k * k), z = q.height - rWheel * (1.f - flat) - k * rWheel * fwd.z;
        if (z <= most + 1e-4f) continue;
        most = z;
        first = q;
        first.normal = norm(V3{0, 0, flat} - V3{fwd.x, fwd.y, 0.f} * k);
      }
      first.height = most;
      level[i] = h.height + std::max(h.water, h.bog);
      first.water = std::max(first.water, h.water);
      first.bog = std::max(first.bog, h.bog);
      h = first;
    }
    d = (hpW.z - h.height) / std::max(up.z, 0.2f);
    // hardpoint to wheel centre (a flat tyre stands lower, folded under its rim)
    const float r = (damage_.flat(i) ? rWheel - kFlatDrop : rWheel) + tyreRest_[i];  // (unloaded)
    const float c = susp_[i];
    squash[i] = r - (d - (cMax_ - c));  // the tyre between the wheel, where it is now, and the ground
    w.surface = h.type;
    w.ground = h.stage ? stageGround(h.verge, h.soft, soak_, ground_->roadSurface()) : surface(h.type);
    w.mud = h.type == SurfaceType::Mud ? 1.f : h.soft * soak_;
    w.water = h.water;
    w.bog = h.bog;
    if (!ground_->rough()) level[i] = h.height + h.water;
    // (out of the water it drips dry over some 15 m: a prior)
    if (h.water + h.bog > 0.05f) drip_[i] = 1.f; else drip_[i] = std::max(drip_[i] - std::fabs(w.omega * rWheel) * dt / 15.f, 0.f);
    wheelWet_[i] = std::max(roadWet_[i], drip_[i]);
    // (tipped past ~75 degrees the wheels no longer stand on the road: the
    // body does, below)
    w.grounded = squash[i] > 0.f && dot(up, h.normal) > 0.25f;
    // how fast the tyre is squashed: the wheel's speed against the ground's rise under it
    const V3 vh = vel_ + cross(angVel_, hpW - pos_);
    const V3 across = vh - up * dot(vh, up);
    squashV[i] = -wheelV_[i] - dot(across, h.normal) / std::max(dot(up, h.normal), 0.25f);
    comp[i] = c;
    w.centre = hpW - up * (cMax_ - std::min(c, cMax_));
    cp[i] = hpW - up * d;
    nrm[i] = h.normal;
    w.contact = cp[i];
  }
  // each wheel is a mass of its own between two springs, the suspension's to the body and the tyre's
  // to the ground: it hops off a kerb and leaves the road over a ripple (it followed the
  // ground exactly before, with no weight, and kept more grip than a real one)
  float fz[4], fs[4], cdot[4];  // the tyre's load; the suspension's push on the body
  for (int i = 0; i < 4; ++i) {
    const float c = comp[i];
    const V3 hpv = vel_ + cross(angVel_, R.mul(hp_[i]));
    cdot[i] = wheelV_[i] - dot(hpv, up);
    const float cd = cdot[i];
    // digressive damper: stiff low-speed slope, blow-off past dampKnee so
    // kerbs and ruts don't launch the car (rebound takes the larger share)
    const float rr = std::max(spec_.reboundRatio, 0.1f);
    const float cSlow = c_[i] * (cd < 0.f ? 2.f * rr / (1.f + rr) : 2.f / (1.f + rr));
    const float av = std::fabs(cd), knee = std::max(spec_.dampKnee, 1e-3f);
    const float fDampMag = av <= knee ? cSlow * av : cSlow * (knee + spec_.dampFastRatio * (av - knee));
    float f = k_[i] * c + (cd < 0.f ? -fDampMag : fDampMag);
    // progressive polyurethane bump rubber over the last 22% of travel
    // (Dixon ch. 2), followed by the hard stop past cMax_
    const float bumpSpan = std::max(0.22f * s.travel, 0.008f);
    const float soft = c - (cMax_ - bumpSpan);
    if (soft > 0.f) {
      const float u = std::min(soft / bumpSpan, 1.f);
      f += 6.5f * k_[i] * u * u * soft + 1.5f * c_[i] * u * std::max(cd, 0.f);
    }
    const float hard = c - cMax_;
    // a rally damper's hydraulic stop: over the last of its travel its oil is forced through ever less, which takes in a landing that a
    // spring would throw back (0.6 of the travel, up to four times the damper, and only faster than 1 m/s, which no braking reaches: priors)
    if (s.hydraulicStops) f += 4.f * c_[i] * clampf(1.f - (cMax_ - c) / (0.6f * s.travel), 0.f, 1.f) * std::max(cd - 1.f, 0.f);
    if (hard > 0.f) f += 12.f * k_[i] * hard + 2.5f * c_[i] * std::max(cd, 0.f);
    if (c < 0.f) f += 12.f * k_[i] * c + 2.5f * c_[i] * std::min(cd, 0.f);  // hanging on its droop stop
    fs[i] = f;
    fz[i] = w_[i].grounded ? std::max(s.tyreSpring * pe[i].spring * squash[i] + s.tyreDamp * squashV[i], 0.f) : 0.f;
    // a landing: how fast the wheel still closes as it meets the hard stop
    const bool stop = c >= cMax_;
    if (stop && !atStop_[i] && damageOn) damage_.landing(s, i, cd);
    atStop_[i] = stop;
  }
  // a beam axle's middle, where its gears are, hangs 0.14 m below the wheels' own (a prior: a 0.28 m housing): between deep ruts it
  // rests on the ground and takes the load off the tyres, and drags
  V3 hung[2] = {}, hungAt[2] = {};
  if (s.springBase > 0.f && ground_->rough())
    for (int ax = 0; ax < 2; ++ax) {
      const int l = 2 * ax, r = l + 1;
      const V3 at = (w_[l].centre + w_[r].centre) * 0.5f - up * 0.14f;
      const float deep = ground_->query(at.x, at.y).height - at.z;
      if (deep <= 0.f) continue;
      const V3 v = vel_ + cross(angVel_, at - pos_);
      const float n = clampf(1.5e5f * std::min(deep, 0.2f) - 3000.f * 0.5f * (wheelV_[l] + wheelV_[r]), 0.f, 0.8f * s.mass * kG);
      wheelV_[l] += dt * 0.5f * n / mu_; wheelV_[r] += dt * 0.5f * n / mu_;
      const float flat = std::hypot(v.x, v.y);
      hung[ax] = V3{v.x, v.y, 0.f} * (-0.5f * n / std::max(flat, 0.3f));  // (steel through earth: a prior)
      hungAt[ax] = at;
    }
  // anti-roll bars and heave (third) springs, wheel to wheel through the body
  for (int ax = 0; ax < 2; ++ax) {
    const int l = 2 * ax, r = l + 1;
    float f = (ax == 0 ? s.arbF : s.arbR) * (comp[l] - comp[r]);
    if (s.springBase > 0.f) {  // (a beam axle's: what one wheel's rise alone does not ask of its springs, and of its dampers further out)
      constexpr float kDamperBase = 0.8f;  // (half the distance between them over half the track: a prior; as far in as the springs, the axle tramps)
      f -= 0.5f * ((1.f - s.springBase * s.springBase) * k_[l] * (comp[l] - comp[r]) + (1.f - kDamperBase * kDamperBase) * c_[l] * clampf(cdot[l] - cdot[r], -2.f, 2.f));
    }
    const float heave = ax == 0 ? s.heaveF : s.heaveR;
    const float fh = heave > 0.f ? 0.5f * heave * 0.5f * (comp[l] + comp[r]) : 0.f;
    fs[l] += fh + f;
    fs[r] += fh - f;
  }
  // geometric anti-dive (braking, fx < 0) and anti-squat (drive, fx > 0):
  // angled suspension arms react part of longitudinal weight transfer directly
  // into the sprung body without compressing the springs (Milliken §17.5)
  const float kGeom = s.cgHeight / std::max(s.wheelbase, 0.5f);
  for (int i = 0; i < 4; ++i) {
    if (w_[i].grounded && fz[i] > 0.f) {
      const bool front = i < 2;
      const float fx = fxFilt_[i];
      float fLink = 0.f;
      if (fx < 0.f) {
        // braking: front resists dive (+), rear resists lift (-)
        fLink = (front ? s.antiDive : -0.8f * s.antiDive) * kGeom * (-fx);
      } else if (fx > 0.f) {
        // acceleration: rear resists squat (+), front resists lift (-)
        fLink = (front ? -0.5f * s.antiSquat : s.antiSquat) * kGeom * fx;
      }
      fs[i] += clampf(fLink, -0.5f * fz[i], 0.5f * fz[i]);
    }
    // the wheel between them
    wheelV_[i] += dt * ((fz[i] - fs[i]) / mu_ - kG * up.z);
    const float bodyV = dot(vel_ + cross(angVel_, R.mul(hp_[i])), up);
    susp_[i] = clampf(comp[i] + dt * (wheelV_[i] - bodyV), -0.05f, cMax_ + 0.08f);
  }

  // --- engine torque ---
  const float evLimit = units_.limit() * damage_.pack();
  if (ev) core_.setMotorLimits(std::min(share * units_.limit(), battery_.driveLimit() * damage_.pack()), battery_.spec().regenW * battery_.regenLimit() * evLimit * share, share);
  if (ev) {
    const float nm = s.mass * kG * rWheel / (std::fabs(gearRatio(1)) * std::max(engineSpec_.motor.liftRegenNm, 1.f));  // of its preset's, for 1 g
    core_.setLiftRegen(liftBrakingG(s.liftG, in.regen) * nm, in.regen >= kOnePedal, s.liftG * nm);
  }
  if (drownT_ > 0.f && (drownT_ -= dt) <= 0.f) { drownT_ = 0.f; omegaE_ = std::max(omegaE_, engineSpec_.idleRpm / kRadToRpm); locked_ = false; }  // (the starter turns it)
  const bool fires = damage_.power() > 0.f && drownT_ <= 0.f;
  core_.setAntiLag(s.antiLag);
  eng_ = core_.step(dt, engineRpm(), throttle_, aheadPa, fires, shiftCut());  // (stopped by damage or water: no firing)
  // (an electric car has no idle: its motors are asked for the same push, fading as it reaches walking pace)
  if (ev && creep_ > 0.f && fires) {
    const float v = std::max(speedMs() * sgn(G), 0.f), push = creepNm * (1.f - v / kEvCreepMs);
    // (nothing to do with the regeneration above walking pace)
    eng_.torqueNm += creep_ * clampf(1.5f * kEvCreepMs - v, 0.f, 1.f) * std::max(push - eng_.torqueNm, 0.f);
  }
  float Te = eng_.torqueNm - (1.f - std::min(launching_ ? 1.f : tcOut_, escCut_)) * eng_.indicatedNm;
  if (Te > 0.f) Te *= fires ? damage_.power() : 0.f;  // (a damaged engine or its cooling)
  // engine drag torque control (MSR, fitted with ABS): while a driven wheel
  // slides past its peak under engine braking, the throttle opens to cancel
  // the drag. Without it the open diff sent the overrun torque to a corner's
  // unloaded inner wheel and locked it, ABS or not.
  if (abs && Te < 0.f) {
    for (int i = 0; i < 4; ++i)
      if (drive_[i] > 0.f && w_[i].grounded && (G < 0.f ? -1.f : 1.f) * w_[i].f.slipRatio < -peakSlipRatio(s.tyre)) Te = 0.f;
  }
  if (shifting) {
    // the gearbox's controller holds the engine to the new gear's speed: a
    // throttle blip on a downshift, an ignition cut on an upshift
    const float target = std::max(std::fabs(G * wIn), engineSpec_.idleRpm / kRadToRpm);
    Te = clampf(engineSpec_.inertia * (target - omegaE_) / 0.03f, -0.8f * core_.peakTorque(), 1.2f * core_.peakTorque());
    if (cue_.on) {
      const float off = (omegaE_ - target) / std::max(target, 1.f);
      if (cue_.up ? off < 0.02f : off > -0.02f) cue_.on = false;
      cue_.cut = cue_.up && engineSpec_.fuel.heldShift && throttle_ > 0.05f;
      cue_.throttle = cue_.up ? (cue_.cut ? throttle_ : 0.f) : core_.pedalFor(Te, engineRpm(), aheadPa);
    }
  }
  if (!shifting) cue_.on = false;
  {  // (a throttle, or the foot on it, takes 60 ms from shut to open: a prior)
    const float want = cue_.on ? cue_.throttle : throttle_;
    heard_ += clampf(want - heard_, -dt / 0.06f, dt / 0.06f);
  }
  const float Je = engineSpec_.inertia;

  // --- tyres: forces at the current wheel speeds, plus their slope in ω for
  //     the semi-implicit wheel update ---
  const float Iw = s.tyre.inertia;
  // the road under the car: its lean to the road (not to the horizon, on a
  // banking), how hard it is pressed on it against its weight on the level
  // (more in a banked turn or a dip, less over a crest), and the road's own
  // help round a left turn; the last two as a driver feels them, over 0.15 s
  V3 road{0, 0, 0};
  float sumFz = 0;
  int down = 0;
  for (int i = 0; i < 4; ++i) if (w_[i].grounded) { road = road + nrm[i]; sumFz += fz[i]; ++down; }
  road = down ? norm(road) : V3{0, 0, 1};
  {
    const float v2 = dot(vel_, vel_), mu0 = std::max(gripAccel(0.f), 1e-3f);
    const float share = clampf(sumFz / (s.mass * kG * gripAccel(std::sqrt(v2)) / mu0), 0.5f, 3.f);
    const V3 lh = norm(V3{R.col(1).x, R.col(1).y, 0.f});
    const float help = down ? clampf(dot(road, lh), -0.8f, 0.8f) : 0.f;
    const float k = std::min(dt / 0.15f, 1.f);
    loadShare_ += (share - loadShare_) * k;
    bankSin_ += (help - bankSin_) * k;
  }
  const float rollDeg = std::asin(clampf(dot(R.col(1), road), -0.5f, 0.5f)) * 57.29578f;
  const float sinCaster = std::sin(s.casterDeg * 0.01745329f);
  TyreForce tf[4];
  float dfx[4], vxw[4], vyw[4];
  V3 fwdW[4], sideW[4];
  for (int i = 0; i < 4; ++i) {
    WheelState& w = w_[i];
    w.steerAngle = (i < 2 ? ackermannSteer(steer, hp_[i].y, s.wheelbase, s.ackermann) : bushToe(i)) + damage_.toe(i);
    w.load = fz[i];
    const V3 n = nrm[i];
    const V3 f0 = Quat::axisAngle(up, w.steerAngle).rotate(fwdB);
    fwdW[i] = norm(f0 - n * dot(f0, n));
    sideW[i] = cross(n, fwdW[i]);
    const V3 vc = vel_ + cross(angVel_, cp[i] - pos_);
    vxw[i] = dot(vc, fwdW[i]);
    vyw[i] = dot(vc, sideW[i]);
    // static camber + caster camber gain on steer + compensated body roll
    const float sideSign = (i % 2 == 0) ? 1.f : -1.f;
    const float casterGain = i < 2 ? sideSign * w.steerAngle * sinCaster * 57.29578f : 0.f;
    const float rollCamber = -sideSign * rollDeg * (i < 2 ? 0.65f : 0.40f);
    const float camberEffDeg = (i < 2 ? s.camberF : s.camberR) + casterGain + rollCamber;
    // wheel top tilt toward +Y (wheel left): positive when leaning into a left turn (vyw < 0)
    const float tiltLeftDeg = sideSign * camberEffDeg - s.camberCompDegPerKN * fyApplied_[i] * 1e-3f;  // (the bushes give outward)
    const float leanIntoDeg = tiltLeftDeg * clampf(-vyw[i] / 0.5f, -1.f, 1.f);
    // Pacejka MF 5.2 (ch. 4): mild camber thrust (~0.5%/deg) + pDy3 (~0.0006/deg^2)
    const float camberMult = 1.f + clampf(0.005f * leanIntoDeg - 0.0006f * camberEffDeg * camberEffDeg, -0.03f, 0.03f);
    // off-track tread contamination on sealed surfaces
    const float dirtMult = sealed(w.surface) ? (1.f - 0.18f * w.tyreDirt) : 1.f;
    // a tyre let down stands longer on the ground: on soft ground its mobility goes with the square root of how much it is squashed
    // (Turnage's mobility number, from memory), which it owes as less sinking and, by half of it, as grip (a prior)
    float_[i] = Ruts::soft(w.surface) || w.mud > 0.5f ? 1.f / std::sqrt(std::max(pe[i].spring, 0.4f)) : 1.f;
    const float bite = treadGrip(i < 2 ? s.tyre : tyreRear_, w.ground.loose);
    const float grip = w.ground.grip * (bite > 1.f ? 1.f + (bite - 1.f) * (1.f - 0.7f * w.clog) : bite) * (w.surface == SurfaceType::Snow ? s.tyre.snowBite : 1.f) * wetGrip(w.surface, wheelWet_[i], vxw[i], s.slicks) * wheelGrip_[i] * camberMult * dirtMult * (0.5f + 0.5f * float_[i]) * w.heat.grip(s.heat) * pe[i].grip * damage_.wheelGrip(i);
    if (fz[i] > 0.f) {
      TyreParams tp = onSurface(i < 2 ? s.tyre : tyreRear_, w.ground.loose);
      tp.kyMax = pe[i].kyMax; tp.kyLoad = pe[i].kyLoad; tp.kx = pe[i].kx;
      tp.trailMul = patchHalfLength(fz[i], s.tyreSpring * pe[i].spring, rWheel) / patchHalfLength(tp.fz0, s.tyreSpring, rWheel);
      tf[i] = tyreForce(tp, vxw[i], vyw[i], w.omega, fz[i], grip);
      const float h = 0.01f;
      const TyreForce t2 = tyreForce(tp, vxw[i], vyw[i], w.omega + h, fz[i], grip);
      dfx[i] = std::max((t2.fx - tf[i].fx) / h, 0.f);
    } else {
      tf[i] = TyreForce{};
      dfx[i] = 0.f;
    }
  }

  // an electric car's motors do what they can of the braking the pedal asks for (the total, and its
  // split between the axles, stay the brakes'); friction does the rest
  float regenW = 0.f;
  if (ev) {
    float askW = 0.f;
    bool absOn = false;
    for (int i = 0; i < 4; ++i) {
      if (drive_[i] > 0.f) askW += clampf(in.brake, 0.f, 1.f) * absK_[i] * s.brakeTorque * (i < 2 ? bias_ : 1.f - bias_) * 0.5f * std::fabs(w_[i].omega);
      absOn = absOn || absK_[i] < 0.95f;
    }
    const float wm = std::fabs(omegaE_);
    // (what lifting off already takes comes out of the same limits)
    const float mostW = std::min({battery_.spec().regenW * battery_.regenLimit() * evLimit * share, engineSpec_.motor.peakTorque * share * wm,
                                  (absOn ? kRegenAbsG : kRegenG) * s.mass * kG * std::fabs(speedMs())});
    const float canW = std::max(mostW - std::max(-Te * omegaE_, 0.f), 0.f) * clampf(wm / 90.f - 0.1f, 0.f, 1.f);
    const float want = askW > 1.f && G != 0.f && damage_.power() > 0.f ? blended(askW / std::max(canW, 1.f)) : 0.f;
    brakeRegen_ += (want - brakeRegen_) * std::min(dt / 0.05f, 1.f);
  }

  // one-pedal driving holds the car once it has stopped, on its brakes, until the pedal asks for drive (as the makers' manuals
  // describe it, from 3 km/h; how hard and how fast are priors)
  constexpr float kHoldG = 0.4f;
  const bool holding = ev && in.regen >= kOnePedal && gear_ != 0 && throttle_ <= core_.coastPedal(0.f) && std::fabs(speedMs()) < 0.83f;
  hold_ = clampf(hold_ + (holding ? 2.f : -8.f) * dt, 0.f, 1.f);

  // brake and rolling-resistance torque magnitudes per wheel
  float tb[4];
  // the front axle's braking slip: EBD's reference for the rears
  const float frontSlip = std::min(std::min(w_[0].f.slipRatio, w_[1].f.slipRatio), 0.f);
  for (int i = 0; i < 4; ++i) {
    const bool front = i < 2;
    // ABS: pressure falls fast while the wheel is past the tyre's peak slip
    // and comes back as it rolls again, as a road car's ABS cycles. EBD
    // (electronic brake-force distribution, standard with ABS): a rear wheel
    // may not brake at more slip than the fronts, so as braking moves the
    // weight forward the light rears keep their sideways grip.
    if (abs && w_[i].grounded && std::fabs(speedMs()) > 2.f) {
      const float limit = front ? -peakSlipRatio(s.tyre) : std::max(-peakSlipRatio(tyreRear_), frontSlip - 0.01f);
      // the pressure follows the slip toward its target, faster down than up
      // (valves dump quicker than the pump refills: rates priors). A dump to
      // nothing at each lock cost a light car a quarter of its grip.
      const float e = w_[i].f.slipRatio / std::min(limit, -1e-3f) - kAbsTarget;  // + past it
      absK_[i] = clampf(absK_[i] - clampf(30.f * e, -10.f, 60.f) * dt, 0.f, 1.f);
    } else {
      absK_[i] = 1.f;
    }
    float tbBrake = clampf(in.brake, 0.f, 1.f) * absK_[i] * s.brakeTorque * (front ? bias_ : 1.f - bias_) * 0.5f;
    // rotor friction vs temperature (Limpert, Brake Design and Safety):
    // iron holds up to fadeC then fades; carbon bites best warm (>300°C)
    float fade = 1.f;
    const float tB = w_[i].brakeTempC;
    if (s.carbonBrakes) {
      if (tB < 300.f) fade = 0.78f + 0.22f * clampf((tB - 20.f) / 280.f, 0.f, 1.f);
      else if (tB > s.brakeFadeC) fade = clampf(1.f - 0.35f * (tB - s.brakeFadeC) / 250.f, 0.65f, 1.f);
    } else if (tB > s.brakeFadeC) {
      fade = clampf(1.f - 0.45f * (tB - s.brakeFadeC) / 300.f, 0.55f, 1.f);
    }
    tbBrake *= fade;
    // lumped rotor thermal balance: friction heating minus forced convection + radiation
    {
      const float wheelW = tbBrake * std::fabs(w_[i].omega);
      const float regen = drive_[i] > 0.f ? brakeRegen_ : 0.f;  // (friction alone where no motor turns)
      regenW += regen * wheelW;
      const float powerW = 0.85f * (1.f - regen) * wheelW;
      const float mDisc = front ? s.brakeMassF : s.brakeMassR;
      const float cp = s.carbonBrakes ? 1300.f : 460.f;
      const float area = front ? 0.30f : 0.22f;  // ventilated rotor faces + internal cooling vanes (Limpert ch. 7)
      const float hConv = 15.f + 4.5f * std::pow(std::max(std::fabs(vxw[i]), 0.f), 0.8f);
      const float tK = tB + 273.15f, tAmbK = 293.15f;
      const float eps = s.carbonBrakes ? 0.85f : 0.65f;
      const float pCool = hConv * area * (tB - 20.f) + eps * 5.67e-8f * area * (tK * tK * tK * tK - tAmbK * tAmbK * tAmbK * tAmbK);
      w_[i].brakeTempC = clampf(tB + (powerW - pCool) / (mDisc * cp) * dt, 20.f, 1400.f);
    }
    tb[i] = tbBrake;
    tb[i] += 0.25f * hold_ * s.mass * kG * kHoldG * rWheel;
    if (!front) tb[i] += clampf(in.handbrake, 0.f, 1.f) * s.handbrakeTorque * 0.5f;
    // the tyre's own rolling resistance turns against the wheel; what a soft
    // surface adds (ploughing and compacting it) pushes back on the car
    // through the wheel, not as a brake on it: a towed wheel in gravel rolls
    // on, nearly free (Wong, Theory of Ground Vehicles, ch. 2). It is with
    // the sinkage drag, below.
    // (a flat one, folding and rubbing on itself, some ten times as much: a prior)
    tb[i] += (damage_.flat(i) ? 0.12f : std::min(w_[i].ground.rollRes, kHardRoll) * pe[i].roll) * fz[i] * rWheel;
  }

  // --- stability control (ESC), as on road cars since the late 1990s,
  // against oversteer only: the yaw rate the steering asks for (a bicycle
  // model with a road car's understeer, characteristic speed 25 m/s, capped by
  // the grip under the tyres) against the car's. When the car yaws past it (or
  // against it), or its body slip passes 5°, it brakes the outer front wheel
  // for a correcting yaw moment and trims the engine.
  if (ev) {
    const float shaftW = Te * omegaE_ - regenW;
    const bool cooled = !damage_.coolantLost();
    units_.step((1.f - battery_.spec().driveEff) * std::fabs(shaftW), dt, cooled);
    battery_.step(damage_.cutOff() ? 0.f : shaftW + (shaftW < 0.f ? 0.f : 600.f), dt, cooled);  // (600 W for its pumps and electronics)
    motorNm_ = Te - regenW / std::max(std::fabs(omegaE_), 20.f);
  }
  escCut_ = 1.f;
  escOn_ = false;
  {
    const M3 Rb = rot_.toMat3();
    const float vx = dot(vel_, Rb.col(0)), vy = dot(vel_, Rb.col(1));
    if (in.stability && s.esc && vx > 5.f) {
      const float r = dot(angVel_, Rb.col(2));
      const float delta = 0.5f * (w_[0].steerAngle + w_[1].steerAngle);
      float grip = 0;
      int n = 0;
      for (int i = 0; i < 4; ++i)
        if (w_[i].grounded) { grip += w_[i].ground.grip * wetGrip(w_[i].surface, wheelWet_[i], vx, s.slicks) * wheelGrip_[i]; ++n; }
      grip = n ? grip / float(n) : 1.f;
      const float vch = 25.f;
      const float rMax = 0.9f * cornerAccel(vx, grip, delta) / vx;
      const float rRef = clampf(vx * delta / (s.wheelbase * (1.f + (vx / vch) * (vx / vch))), -rMax, rMax);
      const float dead = 0.12f + 0.2f * std::fabs(rRef);
      // excess yaw in the car's own direction of rotation
      float over = 0.f;
      if (r * rRef >= 0.f) over = std::max(std::fabs(r) - std::fabs(rRef) - dead, 0.f);
      else over = std::max(std::fabs(r) - dead, 0.f);
      const float beta = std::atan2(vy, vx);
      const float betaOver = std::max(std::fabs(beta) - 0.087f, 0.f);  // past 5°
      // the tail swinging out: body slip and yaw rate the same way round
      const float slide = (beta * r < 0.f) ? betaOver * 4.f : 0.f;
      const float e = over + slide;
      if (e > 0.f) {
        const float rot = r != 0.f ? r : -beta;
        const float Mz = -(rot > 0.f ? 1.f : -1.f) * inertia_.z * 6.f * e;  // against the rotation
        const int wheel = Mz > 0.f ? 0 : 1;  // the front wheel on the side the moment turns to
        tb[wheel] += std::min(std::fabs(Mz) / (0.5f * s.trackF) * rWheel, 0.35f * s.brakeTorque) * absK_[wheel];
        escCut_ = clampf(1.f - e / 0.3f, 0.2f, 1.f);
        escOn_ = true;
      }
    }
  }

  // --- driveline: wheels, differentials, clutch, engine ---
  // a_i: the wheel's semi-implicit admittance; Δω_i = a_i·(τ_i − r·fx_i)
  float a[4];
  for (int i = 0; i < 4; ++i) a[i] = dt / (Iw + dt * rWheel * dfx[i] * rWheel);
  // what holds each wheel back: the road, and the brakes and rolling resistance. Both belong in
  // the solve: with the brakes left out of it a locked clutch's engine did not have to be slowed
  // with the wheels, and every brake torque in gear acted several times too strong
  float res[4];
  for (int i = 0; i < 4; ++i) {
    const float wi = w_[i].omega;
    res[i] = rWheel * tf[i].fx + tb[i] * clampf(wi / 0.5f, -1.f, 1.f);
  }
  float T = 0;  // torque into the differentials
  // the driveline's losses: less arrives than is sent, whichever end sends it
  const float eff = effSign_ > 0.f ? s.driveEff : 1.f / s.driveEff;
  if (G != 0.f && locked_) {
    float sw2a = 0, swaf = 0;
    for (int i = 0; i < 4; ++i) { sw2a += drive_[i] * drive_[i] * a[i]; swaf += drive_[i] * a[i] * res[i]; }
    T = (dt * Te / Je + G * swaf) / (dt / (Je * G * eff) + G * sw2a);
    if (std::fabs(T / (G * eff)) > cap) locked_ = false;
  }
  if (!(G != 0.f && locked_)) {
    const float slip = omegaE_ - G * wIn;
    T = G != 0.f ? G * eff * cap * sgn(slip) : 0.f;
  }
  effSign_ = T * G >= 0.f ? 1.f : -1.f;
  // limited-slip differentials: semi-implicit clutch-ramp + viscous couplings
  // (and driver-selectable locker) moving torque from the faster side to the
  // slower, up to their locking torque
  float lsd[4] = {0, 0, 0, 0};
  // (the handbrake frees a four-wheel-drive car's centre coupling, as a rally car's does, so the
  // rear wheels can lock while the fronts drive on)
  const bool centreFree = s.drive == Drive::All && in.handbrake > 0.1f;
  const bool lockOn = in.diffLock && s.diffLockable && !centreFree;
  if (s.drive == Drive::All && !centreFree && (!s.diffC.open() || lockOn)) {
    const float wF1 = 0.5f * ((w_[0].omega + a[0] * (drive_[0] * T - res[0])) +
                              (w_[1].omega + a[1] * (drive_[1] * T - res[1])));
    const float wR1 = 0.5f * ((w_[2].omega + a[2] * (drive_[2] * T - res[2])) +
                              (w_[3].omega + a[3] * (drive_[3] * T - res[3])));
    const float aF = 0.25f * (a[0] + a[1]), aR = 0.25f * (a[2] + a[3]);
    const float aSum = aF + aR;
    const float needC = (wF1 - wR1) / aSum;
    float xC = 0.f;
    if (lockOn) {
      xC = clampf(needC, -2500.f, 2500.f);
    } else {
      const bool powerC = T * (wF1 + wR1) >= 0.f;
      const float capRampC = 0.5f * (s.diffC.preload + (powerC ? s.diffC.lockPower : s.diffC.lockCoast) * std::fabs(T));
      const float xRampC = clampf(needC, -capRampC, capRampC);
      const float vTermC = s.diffC.viscous * aSum;
      const float xViscC = vTermC > 0.f ? (needC - xRampC) * vTermC / (1.f + vTermC) : 0.f;
      xC = clampf(xRampC + xViscC, -std::fabs(needC), std::fabs(needC));
    }
    lsd[0] -= 0.5f * xC;
    lsd[1] -= 0.5f * xC;
    lsd[2] += 0.5f * xC;
    lsd[3] += 0.5f * xC;
  }
  for (int ax = 0; ax < 2; ++ax) {
    const int l = 2 * ax, r = l + 1;
    const DiffSpec& d = ax == 0 ? s.diffF : s.diffR;
    const bool lockAxle = lockOn && (s.drive != Drive::All || ax == 1 || s.lockFront);
    if ((d.open() && !lockAxle) || drive_[l] <= 0.f) continue;
    const float aSum = a[l] + a[r];
    const float need = (w_[l].omega - w_[r].omega + a[l] * (drive_[l] * T + lsd[l] - res[l]) -
                        a[r] * (drive_[r] * T + lsd[r] - res[r])) / aSum;
    float x = 0.f;
    if (lockAxle) {
      x = clampf(need, -2500.f, 2500.f);
    } else {
      const float Tax = (drive_[l] + drive_[r]) * T;
      const bool power = Tax * (w_[l].omega + w_[r].omega) >= 0.f;
      const float capRamp = 0.5f * (d.preload + (power ? d.lockPower : d.lockCoast) * std::fabs(Tax));
      const float xRamp = clampf(need, -capRamp, capRamp);
      const float vTerm = d.viscous * aSum;
      const float xVisc = vTerm > 0.f ? (need - xRamp) * vTerm / (1.f + vTerm) : 0.f;
      x = clampf(xRamp + xVisc, -std::fabs(need), std::fabs(need));
    }
    lsd[l] -= x;
    lsd[r] += x;
  }
  // wheels
  float wInNew = 0;
  for (int i = 0; i < 4; ++i) {
    WheelState& w = w_[i];
    const float tau = drive_[i] * T + lsd[i];
    float om = w.omega + a[i] * (tau - rWheel * tf[i].fx);
    // brakes and rolling resistance oppose the spin and cannot reverse it
    // (through the same admittance as the drive: subtracted explicitly as
    // tb·dt/Iw it outweighed the drive at walking pace, where the tyre's
    // stiffness makes a_i tiny, and pinned the wheels in gravel)
    const float db = a[i] * tb[i];
    if (std::fabs(om) <= db) om = 0.f; else om -= db * sgn(om);
    // the tyre force follows the wheel's new speed (semi-implicit)
    tf[i].fx += dfx[i] * (om - w.omega);
    w.omega = om;
    w.spinAngle = std::fmod(w.spinAngle + om * dt, 2.f * 3.14159265f);
    wInNew += drive_[i] * om;
  }
  // engine
  if (G != 0.f && locked_) {
    omegaE_ = G * wInNew;
  } else {
    const float slipBefore = omegaE_ - G * wIn;
    omegaE_ += dt * (Te - (G != 0.f ? T / (G * eff) : 0.f)) / Je;
    if (G != 0.f && cap > 0.f) {
      const float slipAfter = omegaE_ - G * wInNew;
      // relock only if the clutch can carry the engine's torque: unlocked at
      // zero slip (slipBefore 0), the sign test alone relocked at once, snapped
      // the engine back to the wheels' speed every step and threw its torque
      // away (the car stuck on grass and gravel with the engine making 130 N·m)
      if ((slipBefore * slipAfter <= 0.f || std::fabs(slipAfter) < 0.5f) && std::fabs(Te) <= cap) {
        locked_ = true;
        omegaE_ = G * wInNew;
      }
    }
  }
  omegaE_ = std::max(omegaE_, 0.f);
  dirt_.rain(rainMmH_, len(vel_), dt);
  {
    float mud = 0.f, water = 0.f;
    for (const WheelState& w : w_) { mud = std::max(mud, w.bog); water += 0.25f * w.water; }
    dirt_.wallow(mud);
    dirt_.wade(water, len(vel_), dt);
  }

  // --- forces on the body ---
  for (int i = 0; i < 4; ++i) {
    WheelState& w = w_[i];
    // lateral relaxation: the side force builds over the relaxation length
    const float rate = std::min(1.f, std::fabs(vxw[i]) * dt / s.tyre.relaxLen + dt * 20.f);
    fyApplied_[i] += (tf[i].fy - fyApplied_[i]) * rate;
    if (fz[i] <= 0.f) fyApplied_[i] = 0.f;
    const float fxAlpha = std::min(1.f, dt / 0.015f);
    fxFilt_[i] += ((fz[i] > 0.f ? tf[i].fx : 0.f) - fxFilt_[i]) * fxAlpha;
    // mud packs a tread's grooves within a few turns (a prior), and flies out once the tread goes round fast enough: when a lug's depth
    // of it, 15 mm at 1700 kg/m3, is thrown harder than it sticks (1.5 kPa, a prior; clay sticks by some kPa): 59 m/s2, a tread speed of 4.8 m/s
    {
      const float roll = std::fabs(w.omega * rWheel) * dt, thrown = w.omega * w.omega * rWheel / 59.f;
      if (w.grounded && (w.surface == SurfaceType::Mud || w.mud > 0.5f)) w.clog += (1.f - w.clog) * std::min(roll / 6.f, 1.f);
      else if (w.grounded) w.clog -= w.clog * std::min(roll / 25.f, 1.f);
      if (thrown > 1.f) w.clog -= w.clog * std::min(2.5f * (thrown - 1.f) * dt, 1.f);
    }
    // the tread picks dirt up off the track and cleans itself on tarmac, by the metre rolled (priors)
    if (w.grounded) {
      const float rollDist = std::fabs(w.omega * rWheel) * dt;
      if (w.surface == SurfaceType::Gravel) w.tyreDirt = std::min(1.f, w.tyreDirt + rollDist / 8.f);
      else if (w.surface == SurfaceType::Dirt)  // a compacted road: a thinner coat (priors)
        w.tyreDirt += (0.4f - w.tyreDirt) * std::min(rollDist / 30.f, 1.f);
      else if (w.surface == SurfaceType::Grass || w.surface == SurfaceType::Wall)
        w.tyreDirt = std::min(1.f, w.tyreDirt + rollDist / 14.f);
      else if (sealed(w.surface) || w.surface == SurfaceType::Snow || w.surface == SurfaceType::DeepSnow)
        w.tyreDirt = std::max(0.f, w.tyreDirt - rollDist / 60.f);
      dirt_.roll(i, w.surface, rollDist * (1.f + 2.f * w.mud), w.f.slipSpeed, len(vel_), wheelWet_[i]);
    }
    // the tread's heat: slips against the peaks on the surface under it
    {
      const float loose = w.ground.loose;
      const float stretch = 1.f + 1.5f * loose;
      const float kp = (i < 2 ? kpF_ : kpR_) * stretch;
      const float tanAp = (i < 2 ? tanApF_ : tanApR_) * stretch;
      const float combSlip = w.grounded ? std::hypot(tf[i].slipRatio / kp, std::tan(tf[i].slipAngle) / tanAp) : 0.f;
      const float slideX = w.omega * rWheel - vxw[i];
      TyreHeatSpec hs = s.heat;
      if (i >= 2) hs.width *= s.rearWidthRatio;
      const float rollW = w.grounded ? hs.flex * pe[i].roll * fz[i] * std::fabs(w.omega) * rWheel : 0.f;
      // the heat constants belong to a tyre peaking at 0.105 of slip and 8.5 degrees (West,
      // table B.3): the same work at the same share of this tyre's own peaks, or a slick,
      // which peaks sooner, would seem to do less for the same cornering
      const float heatW = w.grounded ? std::fabs(tf[i].fx * slideX) * 0.105f / (i < 2 ? kpF_ : kpR_) +
                                           std::fabs(fyApplied_[i] * vyw[i]) * 0.1495f / (i < 2 ? tanApF_ : tanApR_) : 0.f;
      if (damageOn && w.heat.wornMm >= s.heat.depthMm) damage_.deflate(i);  // (worn through)
      w.heat.step(hs, heatW, rollW, w.grounded ? fz[i] : 0.f, vxw[i], combSlip, rWheel, wheelWet_[i], loose, dt,
                  patchHalfLength(fz[i], s.tyreSpring * pe[i].spring, rWheel) / std::max(patchHalfLength(fz[i], s.tyreSpring, rWheel), 1e-4f),
                  heatOf_.airC, heatOf_.roadC);
    }
    w.f = tf[i];
    w.f.fy = fyApplied_[i];
    w.compression = comp[i];
    const V3 hpW = pos_ + R.mul(hp_[i]);
    const V3 push = up * fs[i];
    force += push;
    torque += cross(hpW - pos_, push);
    // standing still, a tyre sticks: its tread and carcass bend like a spring
    // (the slip forces above only resist a sliding speed, so a car parked on a
    // slope crept down it) up to the grip there is, and let go as it rolls.
    // Along its heading only while the brake holds the wheel
    float holdX = 0.f, holdY = 0.f;
    {
      constexpr float kSpeed = 1.f, kStiff = 1.2e5f;  // m/s, N/m a tyre (a car tyre's lateral stiffness: 1-2e5)
      const float rest = fz[i] > 0.f ? clampf(1.f - std::hypot(vxw[i], vyw[i]) / kSpeed, 0.f, 1.f) : 0.f;
      if (rest <= 0.f) stickX_[i] = stickY_[i] = 0.f;
      else {
        const float most = 0.9f * s.tyre.mu * w.ground.grip * fz[i] / kStiff;
        stickY_[i] = clampf(stickY_[i] + (vyw[i] - stickY_[i] * std::fabs(vxw[i]) / s.tyre.relaxLen) * dt, -most, most);
        const bool held = tb[i] > 1.f && std::fabs(w.omega) < 0.3f;
        const float mostX = std::min(most, tb[i] / rWheel / kStiff);
        stickX_[i] = held ? clampf(stickX_[i] + vxw[i] * dt, -mostX, mostX) : 0.f;
        const float d = std::hypot(stickX_[i], stickY_[i]);
        if (d > most) { stickX_[i] *= most / d; stickY_[i] *= most / d; }
        holdX = -kStiff * stickX_[i] * rest;
        holdY = -kStiff * stickY_[i] * rest;
      }
    }
    const V3 ft = fwdW[i] * (tf[i].fx + holdX) + sideW[i] * (fyApplied_[i] + holdY);
    force += ft;
    torque += cross(cp[i] - pos_, ft);
    // it presses its rut, and digs where it spins
    fresh_[i] = 1.f;
    // (a stage's gutters and ditches, soaked, take one as mud does, by how far they have softened)
    const bool gutter = w.mud > 0.25f && !Ruts::soft(w.surface) && w.surface != SurfaceType::Tarmac;
    if (ruts_ && fz[i] > 0.f && (gutter || Ruts::soft(w.surface))) {
      const V3 way = fwdW[i] * (1.f / std::max(std::hypot(fwdW[i].x, fwdW[i].y), 1e-3f));
      const float gone = (std::hypot(vxw[i], vyw[i]) + std::fabs(w.omega * rWheel - vxw[i])) * dt;
      if (gone > 1e-5f) {
        const float left = ruts_->press(cp[i], way, 0.5f * kTread, gutter ? fz[i] * std::pow(w.mud, 1.25f) : fz[i] / float_[i], gone, gutter ? SurfaceType::Mud : w.surface);
        if (ground_->rough()) fresh_[i] = left;
      }
    }
    // power-law loose-surface sinkage and standing-water displacement drag
    // (Wong ch. 2): grows as |v|^1.5 in soil/gravel and v^2 in water
    if (fz[i] > 0.f) {
      const float vPatch = std::hypot(vxw[i], vyw[i]);
      if (vPatch > 0.2f) {
        const float kSink = w.ground.sinkDrag * (1.f + 0.6f * wheelWet_[i]);
        const float kHydro = 0.020f * wheelWet_[i];
        const float uSink = std::min(vPatch / 20.f, 2.5f);
        // (ploughing at any speed: what the surface's rolling resistance has over a hard road's)
        // (what is pressed down already takes no more work: the share that is left of it, half of it the soil's own drag; a prior)
        const float kPlough = std::max(w.ground.rollRes - kHardRoll, 0.f) * std::min(vPatch, 1.f) * (0.5f + 0.5f * fresh_[i]);
        const float fDrag = fz[i] / float_[i] * (kPlough + kSink * uSink * std::sqrt(uSink) + kHydro * uSink * uSink);
        if (fDrag > 0.f) {
          const V3 vDir = (fwdW[i] * vxw[i] + sideW[i] * vyw[i]) * (1.f / vPatch);
          const V3 fd = vDir * (-fDrag);
          force += fd;
          torque += cross(cp[i] - pos_, fd);
        }
      }
    }
  }
  for (int ax = 0; ax < 2; ++ax) if (hungAt[ax].z != 0.f) { force += hung[ax]; torque += cross(hungAt[ax] - pos_, hung[ax]); }
  // the winch: a synthetic rope of 40 kN/m that pulls and never pushes; its drum winds in at 0.6 m/s with nothing on it and at 0.15 with all
  // it can pull, where its clutch slips (a fast competition winch; all priors)
  if (hooked_) {
    const V3 from = ropeFrom(), to = anchor_ - from;
    const float d = len(to);
    const V3 way = to * (1.f / std::max(d, 0.01f)), v = vel_ + cross(angVel_, from - pos_);
    if (in.reel) ropeOut_ -= dt * (0.6f - 0.45f * std::min(ropePull_ / s.winchN, 1.f));
    constexpr float kRope = 4e4f;
    ropeOut_ = std::max(ropeOut_, d - s.winchN / kRope);
    ropePull_ = d > ropeOut_ ? clampf(kRope * (d - ropeOut_) - 3000.f * dot(v, way), 0.f, 1.1f * s.winchN) : 0.f;
    force += way * ropePull_;
    torque += cross(from - pos_, way * ropePull_);
    if (d < 2.f) unhook();
  }
  // water and liquid mud, a quarter of the car at each wheel: pushed aside by the wheel and by the body from its floor down (drag
  // coefficient 1, a block's: a prior), and holding it up. The body keeps it out from 0.12 m over its floor's lowest up (hullUp) and fills 0.65 of
  // its box in plan (priors), which floats a 1.05 t small car in 0.6 m and a 2.5 t 4x4 in 0.95, as measured full size
  // (UNSW Water Research Laboratory, TR 2017/07); then it leaks in
  bool wet = false;
  float over = 0.f;  // how far the water stands over what the body keeps out
  for (int i = 0; i < 4; ++i) {
    WheelState& w = w_[i];
    w.stirW = 0.f;
    if (std::max(w.water, w.bog) <= 0.f) continue;
    wet = true;
    const bool mud = w.bog > w.water;
    const float rho = mud ? 1600.f : 1000.f;
    const float floorUp = floorOf(s);
    const V3 at = pos_ + R.mul(V3{hp_[i].x, hp_[i].y, floorUp - s.cgHeight});
    const float wheelIn = clampf(level[i] - (w.centre.z - rWheel), 0.f, 2.f * rWheel), bodyIn = clampf(level[i] - at.z, 0.f, s.boxSize.z);
    const V3 v = vel_ + cross(angVel_, at - pos_);
    const float speed = len(v), front = 0.25f * wheelIn + 0.25f * s.boxSize.y * bodyIn, plan = 0.25f * 0.65f * s.boxSize.x * s.boxSize.y;
    V3 f = V3{v.x, v.y, 0.f} * -std::min(0.5f * rho * front * std::hypot(v.x, v.y), 0.01f * s.mass / dt);
    if (bodyIn > 0.f) f.z -= v.z * std::min(0.5f * rho * plan * (std::fabs(v.z) + 0.5f), 0.05f * s.mass / dt);
    if (mud) {
      // it has to be sheared before it moves at all: 500 Pa, times 11 before a blunt body (a cylinder's figure), and along its belly, which
      // it also holds down (all priors)
      const float hold = 500.f * (11.f * front + plan * std::min(bodyIn / 0.05f, 1.f));
      f += v * (-hold / std::max(speed, 0.3f));
    }
    // (and what the tread's slip churns: the submerged share of the tyre's width, 0.23 m, moving past the liquid)
    const float slip = std::fabs(w.omega * rWheel) - std::fabs(dot(vel_, R.col(0))), churn = 0.5f * rho * 0.23f * std::min(wheelIn, rWheel) * slip * slip * std::fabs(slip) * 0.1f;
    w.stirW = std::max(-(f.x * v.x + f.y * v.y), 0.f) + churn;
    const float r1 = rWheel, dip = wheelIn - r1;
    const float disc = r1 * r1 * (0.5f * 3.14159265f + std::asin(clampf(dip / r1, -1.f, 1.f))) + dip * std::sqrt(std::max(r1 * r1 - dip * dip, 0.f));
    const float kept = std::max(bodyIn - (s.hullUp >= 0.f ? std::max(s.hullUp + s.bodyUp - floorUp, 0.f) : 0.12f), 0.f);
    over = std::max(over, kept);
    f.z += rho * kG * (0.8f * 0.25f * disc + (1.f - flood_) * plan * kept);
    force += f;
    torque += cross(at - pos_, f);
  }
  // (a closed car fills in three quarters of a minute with 0.3 m outside, an open one in seconds once it is over the sills; it runs out as fast)
  flood_ = clampf(flood_ + dt * (over > 0.f ? s.tub && over > 0.30f ? 0.3f : over / 0.3f / 45.f : -0.05f), 0.f, 1.f);
  // the engine's air: water at its mouth, raised by the bow wave the car pushes (what its speed can lift, v2/2g, 0.35 m at most: a prior), stops
  // it, and it starts again 8 s after its mouth is clear (turning fast, with its rods bent, or not at all: Damage::drawWater)
  if (!ev && wet) {
    const V3 mouth = pos_ + R.mul(V3{hp_[0].x, 0.f, s.intakeUp + s.modelZ()});
    const float ahead = std::max(dot(vel_, R.col(0)), 0.f), deep = std::max(std::max(w_[0].water, w_[1].water), std::max(w_[0].bog, w_[1].bog));
    const float at = deep > 0.f ? std::max(w_[0].water + w_[0].bog > 0.f ? level[0] : -1e9f, w_[1].water + w_[1].bog > 0.f ? level[1] : -1e9f) + (deep > 0.25f ? std::min(ahead * ahead / (2.f * kG), 0.35f) : 0.f) : -1e9f;
    gulp_ = at > mouth.z ? gulp_ + dt : 0.f;
    if (gulp_ > 0.25f) {
      if (drownT_ <= 0.f && damageOn) damage_.drawWater(omegaE_ * kRadToRpm);
      drownT_ = 8.f;
    }
  }
  // aero: drag against the velocity (scaled by slipstream), downforce along the
  // body's −Z with ground-effect ride-height and pitch balance sensitivity
  const float v2 = dot(vel_, vel_);
  force += vel_ * (-0.5f * kRho * std::max((s.cdA + damage_.extraDrag()) * slipDrag_ + sideCdA_, 0.f) * std::sqrt(v2));
  {
    // downforce on each axle (a broken wing loses its end's share)
    const float fs = s.aeroFront < 0.f ? s.frontWeight : s.aeroFront;
    const float meanComp = 0.25f * (comp[0] + comp[1] + comp[2] + comp[3]);
    const float meanC0 = 0.25f * (c0_[0] + c0_[1] + c0_[2] + c0_[3]);
    const float travelInv = 1.f / std::max(s.travel, 0.02f);
    const float dh = clampf((meanComp - meanC0 - s.bodyUp) * travelInv, -1.f, 1.f);
    const float geMult = 1.f + s.groundEffect * dh;
    const float frontComp = 0.5f * (comp[0] + comp[1]) - 0.5f * (c0_[0] + c0_[1]);
    const float rearComp = 0.5f * (comp[2] + comp[3]) - 0.5f * (c0_[2] + c0_[3]);
    const float pitchShift = s.groundEffect > 0.f ? clampf(0.08f * (s.groundEffect / 0.15f) * (frontComp - rearComp) * travelInv, -0.08f, 0.08f) : 0.f;
    const float fsBal = clampf(fs + pitchShift, 0.15f, 0.75f);
    const float q = 0.5f * kRho * s.clA * geMult * v2;
    V3 ff = up * (-q * fsBal * slipDfF_ * damage_.frontAero()), fr = up * (-q * (1.f - fsBal) * slipDfR_ * damage_.rearAero());
    if (s.openWheels) {  // its wings and floor, each by the gap under it
      aero_.step(s, *ground_, pos_, R, hp_[0].x, hp_[2].x, std::sqrt(v2), dt);
      const float all = 0.5f * kRho * s.clA * v2;
      ff = up * (-all * GroundAero::front(aero_.now(), damage_.frontAero(), damage_.rearAero()) * slipDfF_);
      fr = up * (-all * GroundAero::rear(aero_.now(), damage_.frontAero(), damage_.rearAero()) * slipDfR_);
    }
    const float a = s.wheelbase * (1.f - s.frontWeight), b = s.wheelbase - a;
    force += ff + fr;
    torque += cross(R.mul(V3{a, 0, 0}), ff) + cross(R.mul(V3{-b, 0, 0}), fr);
  }
  // the body on the ground: rolled over, on its side, or bottomed out. Points round the floor, the
  // waist and the roof, each a stiff spring with friction. (Only the wheels touched the ground
  // before, and a car on its roof fell through it.) Stiffness: the car's weight on four points
  // sinks ~2 cm; damping ~0.5 of critical; steel on a road slides at ~0.4 (accident
  // reconstruction puts sliding vehicles at 0.4-0.5 g). Priors.
  {
    const float hx = 0.5f * s.boxSize.x, hy = 0.5f * s.boxSize.y;
    const float floorUp = floorOf(s);
    const float zF = floorUp - s.cgHeight, zW = 0.55f * s.boxSize.z + s.modelZ(), zR = s.boxSize.z + s.modelZ(), zN = s.noseUp + s.modelZ();
    const float roofX = s.openWheels ? 0.15f : 0.22f, roofY = s.openWheels ? 0.2f : 0.70f;
    V3 pts[37] = {{0.85f * hx, 0.85f * hy, zF}, {0.85f * hx, -0.85f * hy, zF}, {-0.85f * hx, 0.85f * hy, zF}, {-0.85f * hx, -0.85f * hy, zF},
                        {0.f, 0.85f * hy, zF}, {0.f, -0.85f * hy, zF},
                        {hx, 0.9f * hy, zW}, {hx, -0.9f * hy, zW}, {-hx, 0.9f * hy, zW}, {-hx, -0.9f * hy, zW},
                        {(roofX - 0.1f) * hx, roofY * hy, zR}, {(roofX - 0.1f) * hx, -roofY * hy, zR},
                        {-(roofX + 0.3f) * hx, roofY * hy, zR}, {-(roofX + 0.3f) * hx, -roofY * hy, zR},
                        {0.98f * hx, 0.55f * hy, zN}, {0.98f * hx, -0.55f * hy, zN}};
    if (s.openWheels) {
      // a stepped floor: a plank 0.3 m wide down the middle from 0.33 m behind the front axle to the rear one, the rest 50 mm above it
      // (FIA Formula One technical regulations 2000, 3.12 and 3.13)
      const float zR0 = (s.clearanceRear >= 0.f ? s.clearanceRear + s.bodyUp : floorUp) - s.cgHeight, xr = hp_[2].x, xf = hp_[0].x - 0.33f;
      const float zF0 = zF + (zR0 - zF) * 0.33f / (hp_[0].x - xr);
      pts[0] = {xf, 0.15f, zF0}; pts[1] = {xf, -0.15f, zF0}; pts[2] = {xr, 0.15f, zR0}; pts[3] = {xr, -0.15f, zR0};
      const float mid = 0.5f * (zF + zR0) + 0.05f;
      pts[4] = {0.5f * (xf + xr), 0.85f * hy, mid}; pts[5] = {0.5f * (xf + xr), -0.85f * hy, mid};
    }
    // (on a 4x4 course the whole belly: stones and crests come up between the wheels, where the points above never look)
    int n = s.noseUp >= 0.f ? 16 : 14;
    if (ground_->rough()) {
      n = 37;
      for (int a = 0; a < 7; ++a)
        for (int b = 0; b < 3; ++b) {
          const float x = 0.85f * hx * (1.f - float(a) / 3.f);
          pts[16 + 3 * a + b] = {x, 0.42f * hy * float(b - 1), s.openWheels ? 0.5f * (pts[0].z + pts[2].z) + (x / (0.85f * hx)) * 0.5f * (pts[0].z - pts[2].z) : zF};
        }
    }
    const float k = s.mass * kG / (4.f * 0.02f), c = std::sqrt(k * 0.25f * s.mass);
    bool down = false;
    uint64_t now = 0;
    for (int j = 0; j < n; ++j) {  // (14 and 15: the bumper's lip; from 16 on: the belly)
      if (j > 13 && j < 16 && s.noseUp < 0.f) continue;
      const V3 q = pts[j];
      const V3 p = pos_ + R.mul(q);
      if (p.z - pos_.z > 0.f && up.z > 0.7f) continue;  // (upright: only the floor can touch)
      const GroundHit h = ground_->query(p.x, p.y);
      const float deep = (h.height - p.z) * h.normal.z;
      if (deep <= 0.f) continue;
      const V3 v = vel_ + cross(angVel_, p - pos_);
      const float vn = dot(v, h.normal);
      const float fn = std::max(k * std::min(deep, 0.25f) - c * vn, 0.f) * (j > 13 && j < 16 ? 0.3f : 1.f);  // (a bumper gives: a prior)
      const V3 vt = v - h.normal * vn;
      const V3 f = h.normal * fn + vt * (-0.4f * fn / std::max(len(vt), 0.3f));
      force += f;
      torque += cross(p - pos_, f);
      down = true;
      if (h.type == SurfaceType::Tarmac || h.type == SurfaceType::Kerb || h.type == SurfaceType::Painted) {
        rubbed(p, vt, h.normal, 0.4f * fn, dt);
        // (heard as a wall's scrape is, in full from a quarter of the car's weight on)
        blow_.scrape = std::max(blow_.scrape, len(vt) * std::min(fn / (0.25f * s.mass * kG), 1.f));
      }
      // each part of the body takes its own blow as it comes down: a car that rolls is struck on
      // its side, its roof and its other side, not once for the whole roll
      now |= uint64_t(1) << j;
      if (!(bodyPts_ >> j & 1) && vn < -0.5f) impact(p, h.normal, -vn, j < 6 || j > 15 ? s.floorBlow : j > 13 ? s.noseBlow : 0.6f);
    }
    bodyPts_ = now;
    bodyDown_ = down;
  }
  // walls: cuboid perimeter points tested against the barrier (never skipped on
  // a fast approach, so the car cannot pass through street barriers)
  const Outline out = outlineOf(s);
  const float hx = 0.5f * (out.ahead + out.behind), hy = out.side, shift = 0.5f * (out.ahead - out.behind);  // (its middle is not the centre of gravity)
  if (ground_->walled()) {
    static const float kPts[10][2] = {
        {-1.f, -1.f}, {-0.5f, -1.f}, {0.f, -1.f}, {0.5f, -1.f}, {1.f, -1.f},
        {-1.f,  1.f}, {-0.5f,  1.f}, {0.f,  1.f}, {0.5f,  1.f}, {1.f,  1.f},
    };
    bool touching = false, deepTyres = false;
    float maxOver = -1e9f, deepVn = 0.f;
    V3 deepP = pos_, deepInward{1, 0, 0};
    const float mScale = s.mass / 1300.f;
    auto checkPt = [&](float lx, float ly) {
      const V3 p = pos_ + R.mul(V3{lx, ly, 0.f});
      const GroundHit hp = ground_->query(p.x, p.y);
      const V3 vp = vel_ + cross(angVel_, p - pos_);
      const float vn = dot(vp, hp.inward);
      // tyre wall stands in front of the hard barrier on gravel corners
      const float crush = std::fabs(hp.lateral) - (ground_->barrier(hp.lateral) - Ground::kTyreWall);
      if (crush > 0.f) {
        const GroundHit hw = hp.type == SurfaceType::Wall ? hp : ground_->query(p.x - hp.inward.x * 2.f, p.y - hp.inward.y * 2.f);
        if (hw.tyres) {
          const V3 fTyre = hp.inward * std::max(0.f, 2.0e4f * mScale * crush - 3.5e4f * mScale * vn);
          force += fTyre;
          torque += cross(p - pos_, fTyre);
          touching = true;
          if (crush > maxOver) { maxOver = crush; deepP = p; deepInward = hp.inward; deepVn = vn; deepTyres = true; }
        }
      }
      // hard barrier behind the tyres (or bare concrete street wall)
      const float over = std::fabs(hp.lateral) - ground_->barrier(hp.lateral);
      if (over > 0.f) {
        const float fn = 2.6e5f * mScale * over - 8.0e3f * mScale * std::min(vn, 0.f);
        const V3 vt = vp - hp.inward * vn;
        const float vtl = len(vt);
        V3 ft{0, 0, 0};
        if (vtl > 0.2f) {
          const float fMag = std::min(0.30f * fn, s.mass * vtl * 0.25f / std::max(dt, 1e-4f));
          ft = vt * (-fMag / vtl);
          if (ground_->hardWalls()) rubbed(p, vt, hp.inward, fMag, dt);
        }
        const V3 fw = hp.inward * fn + ft;
        force += fw;
        torque += cross(p - pos_, fw);
        touching = true;
        if (over > maxOver) { maxOver = over; deepP = p; deepInward = hp.inward; deepVn = vn; deepTyres = false; }
      }
    };
    for (const auto& pt : kPts) checkPt(shift + pt[0] * hx, pt[1] * hy);
    checkPt(shift + hx, 0.f);
    checkPt(shift - hx, 0.f);
    if (touching && !walled_ && deepVn < -0.5f)
      impact(deepP, deepInward, -deepVn, deepTyres ? 0.35f : 1.f);
    walled_ = touching;
    // (along the wall: its own speed, a little less than the car's)
    if (touching) blow_.scrape = std::max(blow_.scrape, std::sqrt(std::max(dot(vel_, vel_) - deepVn * deepVn, 0.f)) * (deepTyres ? 0.3f : 1.f));
  }
  // posts, boards and a stage's trees (Ground::obstacles): circles in plan against the body's
  // rectangle. The first touch is a blow, and settles which way the thing is pushed out; the body
  // then crushes onto it and hardly springs back. How stiffly: as Campbell's line has it crush
  // (Damage.h: 0.057 m for each m/s, whatever the car's weight), so a car stops in about the depth
  // it is dented
  {
    // (all of it in plan, a trunk being upright: level axes along and across the car, which is as
    // wide as it is high when it lies on its side)
    const float lie = std::fabs(up.z), hx = 0.5f * s.boxSize.x, hy = 0.5f * (s.boxSize.y * lie + s.boxSize.z * (1.f - lie));
    const V3 nose = R.col(0);
    const float flat = std::hypot(nose.x, nose.y);
    const V3 ax = flat > 0.1f ? V3{nose.x / flat, nose.y / flat, 0.f} : V3{1.f, 0.f, 0.f}, ay{-ax.y, ax.x, 0.f};
    Struck still[kStruck];
    int n = 0;
    auto was = [&](int oi) -> const Struck* {
      for (int k = 0; k < struckN_; ++k) if (struck_[k].which == oi) return &struck_[k];
      return nullptr;
    };
    for (int oi : ground_->obstaclesNear(pos_.x, pos_.y)) {
      const Obstacle& o = ground_->obstacles()[size_t(oi)];
      if (o.r <= 0.f || n == kStruck) continue;
      const V3 to{o.x - pos_.x, o.y - pos_.y, 0.f}, l{dot(to, ax), dot(to, ay), 0.f};
      const float qx = clampf(l.x, -hx, hx), qy = clampf(l.y, -hy, hy), ex = l.x - qx, ey = l.y - qy, d = std::hypot(ex, ey);
      if (d >= o.r) continue;
      Struck hit{oi, 0.f, 0.f};
      const Struck* before = was(oi);
      if (before) hit = *before;
      else if (d > 1e-4f) { hit.nx = -ex / d; hit.ny = -ey / d; }
      else if (hx - std::fabs(l.x) < hy - std::fabs(l.y)) hit.nx = l.x > 0.f ? -1.f : 1.f;
      else hit.ny = l.y > 0.f ? -1.f : 1.f;
      const float deep = hx * std::fabs(hit.nx) + hy * std::fabs(hit.ny) + o.r + l.x * hit.nx + l.y * hit.ny;
      if (deep <= 0.f) continue;
      still[n++] = hit;
      const V3 p = pos_ + ax * qx + ay * qy, nW = ax * hit.nx + ay * hit.ny;
      const V3 v = vel_ + cross(angVel_, p - pos_);
      const float vn = dot(v, nW);
      const float k = s.mass / (0.057f * 0.057f) * (o.soft < 1.f ? 0.3f : 1.f);
      const float fn = vn < 0.f ? k * deep - 6.f * s.mass * vn : 0.03f * k * deep;
      const V3 vt = v - nW * vn;
      const float vtl = len(vt);
      V3 f = nW * fn;
      if (vtl > 0.2f) f += vt * (-std::min(0.3f * fn, 0.1f * s.mass * vtl / std::max(dt, 1e-4f)) / vtl);
      force += f;
      torque += cross(p - pos_, f);
      if (!before && vn < -0.5f) impact(p, nW, -vn, o.soft);
      // a board on its post breaks off past a walking pace's blow (a prior)
      if (o.soft < 1.f && vn < -2.f) knocked_ = oi;
    }
    for (int k = 0; k < n; ++k) struck_[k] = still[k];
    struckN_ = n;
  }

  force += extF_;
  torque += extT_;
  extF_ = {0, 0, 0};
  extT_ = {0, 0, 0};
  // --- integrate (semi-implicit Euler) ---
  vel_ += (force + up * (dot(force, up) * (s.mass / sprung - 1.f))) * (dt / s.mass);
  const V3 Lb = R.transpose().mul(angVel_);
  const V3 Ib{inertia_.x * Lb.x, inertia_.y * Lb.y, inertia_.z * Lb.z};
  const V3 tb_ = R.transpose().mul(torque) - cross(Lb, Ib);
  const V3 dwb{tb_.x / inertia_.x, tb_.y / inertia_.y, tb_.z / inertia_.z};
  angVel_ += R.mul(dwb) * dt;
  pos_ += vel_ * dt;
  rot_ = rot_.integrate(angVel_, dt);
  // the wheels' speeds are along the car's up axis, which has just turned: carry them over
  {
    const V3 turned = rot_.rotate({0, 0, 1}) - up;
    for (int i = 0; i < 4; ++i) wheelV_[i] += dot(vel_ + cross(angVel_, R.mul(hp_[i])), turned);
  }
  // anti-tunneling barrier clamp on the 4 cuboid corners
  if (ground_->walled()) {
    const M3 R2 = rot_.toMat3();
    float worstPush = 0.f;
    V3 pushN{0, 0, 0};
    bool pushTyres = false;
    for (float cx : {shift - hx, shift + hx})
      for (float cy : {-hy, hy}) {
        const V3 p = pos_ + R2.mul(V3{cx, cy, 0.f});
        const GroundHit hp = ground_->query(p.x, p.y);
        const float over = std::fabs(hp.lateral) - (ground_->barrier(hp.lateral) + 0.12f);
        if (over > worstPush) { worstPush = over; pushN = hp.inward; pushTyres = hp.tyres; }
      }
    if (worstPush > 0.f) {
      pos_ += pushN * worstPush;
      const float vn = dot(vel_, pushN);
      if (vn < 0.f) vel_ -= pushN * ((pushTyres ? 1.00f : 1.30f) * vn);
    }
  }
}

}  // namespace race
