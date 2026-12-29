#pragma once
// Damage from impacts: with other cars, barriers, the tree line and roadside
// objects. An impact is a point on the car (its own frame: +x forward, +y
// left), the direction it was struck in (into the car) and the closing speed.
//
// Crush: Campbell's linear crush model (SAE 740565, 1974): no lasting damage
// below ~2.2 m/s (5 mph, the bumper threshold), then about 25 mm of crush per
// mph above it (~0.057 m per m/s): a 48 km/h barrier hit crushes ~0.6 m, as
// frontal crash tests show. Repeated blows at one spot keep the deepest.
//
// What the crush does:
//  - the body dents where it was struck (drawn, and a little drag);
//  - a blow near a wheel bends its suspension: toe and camber knocked out
//    (a car that pulls to one side, a tyre that grips less), and past a
//    limit the corner breaks (the wheel folds under: almost no grip);
//  - aero devices are fragile: an open-wheel car's front wing loses its
//    downforce to a few centimetres of crush, its rear wing likewise, and a
//    road car's splitter or spoiler more slowly;
//  - a hard landing drives the wheel into its bump stop and bends that corner's strut,
//    the harder it lands the more; past a limit the corner breaks;
//  - a closed road car's airbag fires in a blow from the front that ends its run, and with it
//    the fuel is cut, wherever the engine sits;
//  - a hard enough knock on a wheel, or a tyre worn through, lets its air out: less grip, and
//    a drag that pulls the car to that side;
//  - a hard blow to the engine's end (the nose; mid-engined, the tail) reaches the cooling and the
//    engine: power falls, and past a limit it stops; a mid-engined car's radiators are in its sides.
//  - glass: a side or rear window is toughened, and goes all at once into crumbs when the metal round it is bent; a windscreen
//    is laminated, and cracks but stays in (a long blow from ahead, or on the roof).
// An electric car (setElectric) differs in what it has to break:
//  - a crash that would fire the airbags opens the battery's contactors, whichever side it
//    came from: no drive and no regeneration until the car is repaired;
//  - a broken corner pulls its driveshaft out, and that axle's motor can drive neither wheel;
//  - a frontal blow short of the cut-off opens the coolant loop: nothing at once, but the
//    motors, inverters and battery heat up (Battery.h);
//  - a hard strike under the floor hurts the battery: less power, or the cut-off;
//  - its sides are stiffer, as the sills guard the battery.
// The thresholds of all but the crush are priors (A2), marked where they are set.
#include "vehicle/Math.h"
#include <array>

namespace race {

struct RaceCarSpec;

// a piece knocked off, for the game to throw (Parts.h)
struct Loose {
  V3 at{0, 0, 0}, out{0, 0, 0};  // where, and away from the car (car frame)
  float crush = 0;
  bool wing = false, mirror = false;
};

// a car's glass; Back: all of a side behind its front window
enum class Pane { Screen, Rear, FrontLeft, FrontRight, BackLeft, BackRight };
constexpr int kPanes = 6;

// cracks spreading over the windscreen from a point: how far to the left (-1 .. 1) and up it (0 .. 1), and how badly (0 .. 1)
struct Crack { float u = 0, v = 0, much = 0; };

struct Dent {
  V3 at{0, 0, 0};   // where (car frame, m)
  V3 dir{0, 0, 0};  // the push, into the car (unit)
  float depth = 0, radius = 0;
};

class Damage {
 public:
  static constexpr int kMaxDents = 12;
  // crush (m) for a closing speed (m/s): Campbell's line
  static float crushFor(float speed);
  // a blow at `at` (car frame), pushing along `dir` (into the car), closing at
  // `speed`; `soft` scales the crush (a tyre wall soaks up most of it)
  void impact(const RaceCarSpec&, bool openWheels, V3 at, V3 dir, float speed, float soft = 1.f);
  // The closing speed on a barrier that bends the car as much as something loose of so many kg and m across does at `speed`: the same energy
  // for each metre of the car's width it falls on
  static float sameAs(const RaceCarSpec&, float speed, float kilos, float wide);
  // a wheel at its bump stop, still closing at `speed` (m/s)
  void landing(const RaceCarSpec&, int wheel, float speed);
  void deflate(int wheel) { flat_[wheel] = true; }
  // the engine has drawn in water, which does not give, at so many rpm. Turning slowly it stops unharmed, fast it bends its
  // rods or breaks them (Wikipedia, "Hydrolock"; no figures found: both speeds are priors): 0 unharmed, 1 bent, 2 broken
  static constexpr float kBends = 2200.f, kBreaks = 4500.f;
  int drawWater(float rpm) {
    if (electric_ || rpm < kBends) return 0;
    rods_ = std::max(rods_, rpm < kBreaks ? 1 : 2);
    power_ = rods_ == 2 ? 0.f : std::min(power_, 0.6f);
    return rods_;
  }
  int rods() const { return rods_; }
  bool flat(int wheel) const { return flat_[wheel]; }
  // what has come off since the last call; false when nothing more
  bool takeLoose(Loose& l) { if (nLoose_ == 0) return false; l = loose_[size_t(--nLoose_)]; return true; }
  bool gone(Pane p) const { return (gone_ >> int(p)) & 1; }  // (a windscreen never is)
  int goneMask() const { return gone_; }
  int panesOut() const { int n = 0; for (int i = 0; i < kPanes; ++i) n += (gone_ >> i) & 1; return n; }
  bool mirrorOff(int side) const { return mirrors_[side]; }  // a door mirror knocked off: 0 the left, 1 the right
  int cracks() const { return nCracks_; }  // times it has cracked, or cracked further
  const std::array<Crack, 2>& crack() const { return crack_; }  // spreading from below, and from the roof
  // a window broken since the last call; false when no more
  bool takeGlass(Pane& p) {
    for (int i = 0; i < kPanes; ++i)
      if (((gone_ & ~taken_) >> i) & 1) { taken_ |= 1 << i; p = Pane(i); return true; }
    return false;
  }
  void repair() { const bool ev = electric_; *this = Damage{}; electric_ = ev; }
  void setElectric(bool ev) { electric_ = ev; }
  bool cutOff() const { return cutOff_; }          // the high voltage disconnected
  bool coolantLost() const { return coolantLost_; }
  bool airbag() const { return airbag_; }          // the driver's has fired
  float pack() const { return pack_; }             // battery power left by its own damage
  // an electric car's axle (0 front, 1 rear) can still drive its wheels
  bool axleDrives(int axle) const { return !cutOff_ && !shaftOut(axle); }
  bool shaftOut(int axle) const { return broken_[2 * axle] || broken_[2 * axle + 1]; }

  const std::array<Dent, kMaxDents>& dents() const { return dents_; }
  int dentCount() const { return nDents_; }
  float frontAero() const { return frontAero_; }  // share of the front's downforce left
  float rearAero() const { return rearAero_; }
  float toe(int wheel) const { return toe_[wheel]; }        // rad, + points the wheel left
  float camber(int wheel) const { return camber_[wheel]; }  // rad, either way
  bool broken(int wheel) const { return broken_[wheel]; }
  // engine power left (0 stopped .. 1); an electric car's: whether any motor still drives
  float power() const { return !electric_ ? power_ : axleDrives(0) || axleDrives(1) ? 1.f : 0.f; }
  float extraDrag() const { return drag_; }  // m² of cdA from crumpled panels
  // the tyre's grip left at a wheel: camber tilts the contact patch off the
  // road (about 1% per degree, a prior), a broken corner barely grips
  float wheelGrip(int wheel) const;
  // overall: 0 untouched .. 1 wrecked (for the HUD)
  float severity() const;
  bool any() const {
    for (int i = 0; i < 4; ++i) if (flat_[i] || broken_[i] || toe_[i] != 0.f) return true;
    return nDents_ > 0 || rods_ > 0;
  }

 private:
  std::array<Dent, kMaxDents> dents_{};
  int nDents_ = 0;
  float frontAero_ = 1, rearAero_ = 1, power_ = 1, drag_ = 0;
  float toe_[4] = {0, 0, 0, 0}, camber_[4] = {0, 0, 0, 0};
  bool broken_[4] = {false, false, false, false}, flat_[4] = {false, false, false, false};
  int rods_ = 0;
  bool electric_ = false, cutOff_ = false, coolantLost_ = false, airbag_ = false;
  float pack_ = 1.f;
  bool mirrors_[2] = {false, false};
  int gone_ = 0, taken_ = 0, nCracks_ = 0;
  std::array<Crack, 2> crack_{};
  void glass(const RaceCarSpec&, V3 at, V3 dir, float crush);
  void mirrors(const RaceCarSpec&, V3 at, V3 dir, float crush);
  std::array<Loose, 8> loose_{};
  int nLoose_ = 0;
};

}  // namespace race
