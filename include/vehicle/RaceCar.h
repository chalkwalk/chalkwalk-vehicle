#pragma once
#include <algorithm>
#include "vehicle/CarDirt.h"
#include "vehicle/TyreHeat.h"
#include "vehicle/TyrePressure.h"
#include "vehicle/Battery.h"
#include "vehicle/Math.h"
#include "vehicle/Sparks.h"
#include "vehicle/Ground.h"
#include "vehicle/Damage.h"
#include "vehicle/GroundAero.h"
#include "vehicle/Tyre.h"
#include "es/EngineCore.h"
#include "es/TurboModel.h"
#include "es/Vehicle.h"

namespace race {

enum class Drive { Rear, Front, All };

// A street-based race car. Priors for a ~1300 kg coupé on semi-slicks, to
// calibrate later (A2): ride frequencies 1.9/2.1 Hz and damping ratio 0.35 are
// typical of a firm road/track setup (Milliken, Race Car Vehicle Dynamics, ch. 16).
// A differential's locking: the torque it may move from an axle's faster
// wheel to its slower one is half of (preload + lock x the axle's drive
// torque), lockPower on power and lockCoast on the overrun. All zero is an
// open differential. A clutch-type LSD has a preload and ramp-set locks
// (often 1.5-way: less lock on the overrun); a torque-sensing (Torsen-type,
// helical) one has no preload and lock = (TBR - 1) / (TBR + 1) for its torque
// bias ratio TBR (Chocholek 1988, "The development of a differential for the
// improvement of traction control", IMechE C368/88).
struct DiffSpec {
  float preload = 0, lockPower = 0, lockCoast = 0;  // N·m, -, -
  float viscous = 0;  // speed-sensitive viscous coupling (N·m per rad/s of Δω)
  bool open() const { return preload <= 0.f && lockPower <= 0.f && lockCoast <= 0.f && viscous <= 0.f; }
};

// the steer angle of a front wheel standing y to the left of the centre line
// (m), for a mean steer delta (rad, + left): ackermann 0 steers both wheels
// alike, 1 points every wheel's axis through one centre on the rear axle's
// line, so the inner wheel turns more
inline float ackermannSteer(float delta, float y, float wheelbase, float ackermann) {
  const float t = std::tan(delta);
  const float full = std::atan(t / (1.f - y * t / wheelbase));
  return delta + ackermann * (full - delta);
}

struct RaceCarSpec {
  float mass = 1300, wheelbase = 2.6f, trackF = 1.55f, trackR = 1.55f, cgHeight = 0.48f, frontWeight = 0.55f;
  // what it touches others and walls with, a rectangle seen from above: from the middle between its axles to its nose and its tail, and half its width
  // (m; < 0: boxSize about the centre of gravity)
  float noseAt = -1.f, tailAt = -1.f, sideAt = -1.f;
  V3 boxSize{4.3f, 1.8f, 1.3f};  // inertia from a uniform box of this size, scaled by 0.8
  bool windowNet = false;  // a net behind the driver's window (a closed car's track setup)
  bool lampPod = false;  // four lamps over the bonnet after dark (LampPod.h): a rally setup's; an open-wheeler has nowhere for them
  float rideFreqF = 1.9f, rideFreqR = 2.1f, dampRatio = 0.35f, travel = 0.09f;
  // the damper's rebound (extension) over its bump (compression), about the
  // mean dampRatio sets: passenger cars ~2-3 (Dixon, The Shock Absorber
  // Handbook, 2nd ed., ch. 1; 2 a prior), so a wheel meets a bump softly and
  // the body is held from springing back
  float reboundRatio = 2.f;
  // digressive damper knee (m/s) and fast/slow slope ratio past the knee
  // (Dixon, The Shock Absorber Handbook, 2nd ed., ch. 2: blow-off past ~0.15 m/s)
  float dampKnee = 0.15f, dampFastRatio = 0.45f;
  // third / heave spring rate per axle (N/m): resists symmetric compression
  // (aero downforce, braking pitch) without adding roll stiffness
  float heaveF = 0.f, heaveR = 0.f;
  // geometric anti-dive (braking) and anti-squat (drive) fraction reacted
  // directly through suspension arms (Milliken §17.5 / Gillespie ch. 7)
  float antiDive = 0.25f, antiSquat = 0.20f;
  // a wheel's own mass with its hub, brake and half its links, as a share of the car's, and its tyre's
  // vertical spring (N/m) and damping: together they hop at 11-13 Hz on a saloon (Gillespie, ch. 5).
  // 3% a corner is ~40 kg on a 1300 kg car; 220 kN/m a road tyre's (priors within common figures)
  float unsprung = 0.03f, tyreSpring = 220000.f, tyreDamp = 180.f;
  // how stiffly the engine and the suspension's arms are held to the body, 1 a road car's rubber:
  // for the sound in the cabin only (es::Structure); all priors
  float engineMounts = 1.f, bushes = 1.f;
  bool trackBuilt = false;  // its springs, dampers and bars are a track car's from the factory
  // a beam axle's springs stand inboard of its wheels: half the distance between them over half the track (0: each wheel is
  // sprung alone). Raising one wheel then works its springs by less, and the body rolls more easily, by the square of this
  float springBase = 0.f;
  bool partTime = false;  // four-wheel drive engaged by a lever, both axles tied together: off tarmac only
  float arbF = 30000, arbR = 20000;  // N per m of left-right compression difference
  float maxSteerDeg = 32, brakeTorque = 4500, handbrakeTorque = 2500;
  // the front axle's share of brake torque; < 0: derived so the fronts lock
  // first up to 1 g, as brake systems are designed (front share = static front
  // weight + CoM height x 1 g / wheelbase)
  float liftG = 0.20f;  // an electric car: the most its motors brake with as the accelerator is let up (0.25 in a track setup; both the owner's)
  float brakeBiasFront = -1.f;
  // the steering aid follows the front axle's travel direction with this lag
  // (s), as a driver's hands would: quick yaw keeps the front tyres' damping
  float steerAidLag = 0.05f;
  // how much of a slide past 3 degrees it steers into by itself, and how far either side of that the
  // driver's own input reaches, against what a grip corner needs (RaceCar::steerFor)
  float steerAidShare = 0.7f, slideReach = 1.f;
  // and how far ahead it looks at the slide's angle (s), as a driver feels the tail go before it has gone
  float slideLead = 0.f;
  // steering compliance: the tyres' aligning torque winds up the steering and
  // its bushes, so the front wheels steer less under cornering force. Degrees
  // of steer lost per g of front-axle lateral force: typical of passenger cars,
  // 1-2 deg/g (Gillespie, Fundamentals of Vehicle Dynamics, ch. 6). It is most
  // of a road car's understeer margin, which keeps it stable under braking.
  float complianceDegPerG = 1.5f;
  float cdA = 0.70f, clA = 0.25f;    // m²; clA > 0 is downforce
  // underbody ground-effect sensitivity (fraction of clA gained per full travel
  // of lowering; also scales pitch aero balance shift)
  float groundEffect = 0.15f;
  // static camber (deg, negative = top leaned inward) and front kingpin caster (deg)
  float camberF = -1.0f, camberR = -1.2f, casterDeg = 5.5f;
  // brake rotor thermal model (Limpert, Brake Design and Safety): mass per rotor
  // (kg), fade onset (°C), and carbon-carbon flag (warms to optimal grip ~300°C)
  bool carbonBrakes = false;
  float brakeMassF = 9.0f, brakeMassR = 6.0f, brakeFadeC = 560.f;
  // what the suspension's bushes give under the tyres' forces, deg/kN, as a K&C rig measures it
  // (Milliken, Race Car Vehicle Dynamics, 17.8): camber lost and rear toe-in under Fy, rear toe-in under Fx.
  // Priors
  float camberCompDegPerKN = 0.06f, rearLatToeDegPerKN = 0.025f, rearLongToeDegPerKN = 0.015f;
  TyrePressureSpec pressure;           // cold, and the temperature it is chosen for
  float pressureAdjF = 0.f, pressureAdjR = 0.f;  // the driver's choice: bar more or less, cold
  TyreHeatSpec heat;  // the tread's temperature window and its wear (TyreHeat.h); the rear's width follows rearWidthRatio
  // the front axle's share of the downforce (< 0: the static front weight, so
  // the balance stays as it is at rest); split so a damaged wing shifts it
  float aeroFront = -1.f;
  bool openWheels = false;  // wheels outside the body (Damage: exposed corners, fragile wings)
  bool rallyEngine = false, antiLag = false;  // built for stages; and set up for one, its turbo is kept turning with the foot off (EngineCore)
  bool airbag = false;      // one in the steering wheel (Damage)
  bool screen = false, windows = false;  // a laminated windscreen; toughened side and rear windows (Damage)
  float reverseRatio = 3.4f;  // typical of a manual gearbox
  Drive drive = Drive::Rear;
  float awdFrontSplit = 0.4f;
  DiffSpec diffF, diffR;  // each axle's differential (used where the axle is driven)
  DiffSpec diffC;         // centre differential for Drive::All (couples front & rear axles)
  bool lockFront = false;     // (a four-wheel drive's lock takes in the front axle too)
  float lowRange = 0.f;       // a transfer box's low range: every gear shorter by this (0: none)
  bool diffLockable = false;  // driver-selectable diff lock (AWD centre or truck rear locker)
  // steering geometry's share of full Ackermann. Road cars sit between
  // parallel and full; cars set up for the limit run less, as the loaded
  // outer tyre wants the larger slip angle (Milliken & Milliken, Race Car
  // Vehicle Dynamics, 1995, 19.2). Prior: 0.7 for road cars.
  float ackermann = 0.7f;
  // stability control fitted (road cars since the late 1990s); racing cars have none
  bool esc = true;
  bool paintedTyres = false;  // a racing tyre's name in paint on its sidewall (drawn only)
  bool slicks = false;  // racing slicks: no grooves to clear water (Surface.h, wetGrip)
  // the share of the engine's torque that reaches the driven wheels past the gearbox, joints and
  // final drive (Gillespie, Fundamentals of Vehicle Dynamics, ch. 2: 0.8-0.9 for the whole
  // driveline in low gears, more in direct drive; a constant is a prior)
  float driveEff = 0.92f;
  // the lowest part of the body over the ground at rest, m (< 0: from the tyre's radius)
  float intakeUp = 0.50f;  // the engine's air is drawn from this far over the ground, at its front axle (a prior: behind a headlamp)
  float hullUp = -1.f;     // water under this height runs beneath the body; over it the body keeps it out, and floats (m; -1: 0.12 over its floor)
  float winchN = 0.f;      // the most its winch pulls (N); 0: none
  bool tub = false;        // an open car: water over its sills is in it at once
  float clearance = -1.f;  // (at the model's own height: floorOf adds bodyUp)
  // the lowest of its nose, at the bumper (< 0: none of its own; a single-seater's wing is thin and gives), and the share of a blow there that bends it
  float noseUp = -1.f, noseBlow = 0.6f;
  // how far a setup has raised the body on its springs, m (- lowered): what is drawn and what strikes the ground go with it. cgHeight has it in it (raise())
  float bodyUp = 0.f;
  bool plates = false;  // a guard under the nose and engine, to be seen
  void raise(float h) { cgHeight += h; bodyUp += h; }
  // the model's origin (on the ground, at its own height) in the car's frame, whose origin is the centre of gravity
  float modelZ() const { return bodyUp - cgHeight; }
  // a single-seater's floor: `clearance` is its plank's at the front axle, this the plank's at the rear axle (< 0: level)
  float clearanceRear = -1.f;
  // what a wheel's corner stands at its bump stop without bending, m/s (< 0: from the travel, Damage::landing)
  float stopSpeed = -1.f;
  bool hydraulicStops = false;  // dampers with an oil-filled bump stop, as rally cars have
  // guards under the floor: the share of a blow from the ground that gets past them
  float floorBlow = 0.6f;
  bool absFitted = true;  // anti-lock brakes (and their drag-torque control, MSR)
  TyreParams tyre;
  // staggered tyres: the rear's width over the front's. A tyre's nominal load
  // scales with its width, so a wider rear loses less grip to load sensitivity.
  float rearWidthRatio = 1.f;
  // a rear tyre of its own compound: its grip against the front's, and its curves' shape factors
  // (0: the front's), which say how much of the peak is left once it slides
  float rearGrip = 1.f, rearCx = 0.f, rearCy = 0.f;
  // a car set up to drift: the handbrake opens the clutch, as its driver's foot does, and traction control lets the wheels spin
  bool drift = false;
  // with the feet off the pedals its gearbox lets the idling engine nudge it along (an electric car's motors do as much); a racing car's holds the clutch open
  bool creeps = true;
  float driftSpin = 0.6f;  // the wheelspin its traction control allows, against the road speed
};

// the width a car needs beside another: its body's, or across its wheels where they stand outside it
// the body as a box in the car's frame (its middle the centre of gravity's), from the floor to the roof
inline void bodyBox(const RaceCarSpec& s, V3& lo, V3& hi) {
  const float up = s.clearance >= 0.f ? s.clearance : s.openWheels ? 0.05f : 0.15f;
  lo = {-0.5f * s.boxSize.x, -0.5f * s.boxSize.y, up + s.modelZ()};
  hi = {0.5f * s.boxSize.x, 0.5f * s.boxSize.y, s.boxSize.z + s.modelZ()};
}
// its outline from above, from the centre of gravity: ahead, behind, and each side
struct Outline { float ahead, behind, side; };
inline Outline outlineOf(const RaceCarSpec& s) {
  if (s.noseAt < 0.f || s.tailAt < 0.f || s.sideAt < 0.f) return {0.5f * s.boxSize.x, 0.5f * s.boxSize.x, 0.5f * s.boxSize.y};
  const float mid = s.wheelbase * (0.5f - s.frontWeight);
  return {s.noseAt + mid, s.tailAt - mid, s.sideAt};
}
inline float lengthOver(const RaceCarSpec& s) { const Outline o = outlineOf(s); return o.ahead + o.behind; }
inline float widthOver(const RaceCarSpec& s) { return std::max(2.f * outlineOf(s).side, std::max(s.trackF, s.trackR) + (s.openWheels ? 0.33f : 0.f)); }

// How hard an electric car's motors brake as the pedal is let up, g: level 1 is about a petrol car's engine braking (the saloon's in second and third),
// 3 is all there is without the brake pedal (spec.liftG) but does not stop the car, 2 between them; one pedal is as strong as 3 and goes on to a stop
constexpr int kOnePedal = 4;
constexpr float kLiftLikePetrolG = 0.056f;
inline float liftBrakingG(float most, int level) {
  return level <= 0 ? 0.f : level == 1 ? std::min(kLiftLikePetrolG, most) : level == 2 ? 0.5f * (std::min(kLiftLikePetrolG, most) + most) : most;
}
// what the motors brake with at most, lift-off and pedal together, and with ABS at work (published for this class of car)
constexpr float kRegenG = 0.6f, kRegenAbsG = 0.35f;

struct RaceInput {
  float steer = 0;      // -1..1, + steers left
  float throttle = 0, brake = 0, clutch = 1, handbrake = 0;
  int gear = 1;         // requested; 0 neutral, -1 reverse
  bool tractionControl = true;  // cut the throttle when a driven wheel spins
  bool abs = true;              // ease a wheel's brake while it locks
  bool stability = true;        // ESC: brake single wheels to hold the yaw the steering asks for
  bool low = false;             // low range asked for (when spec.lowRange)
  bool reel = false;            // the winch winds in (once hooked, RaceCar::hook)
  bool diffLock = false;        // lockable differential engaged (when spec.diffLockable)
  int regen = 2;                // an electric car: how hard it slows as the pedal is let up, 0 coasts .. 3, and kOnePedal
};

// Driver aid on the steering input (not physics): the share of full lock
// available at a speed. A road car reaches its grip limit at about L·μg/v² of
// steer (2.6 m, 1 g, 30 m/s: ~1.6° plus the tyres' slip), so full lock at speed
// is only ever a spin; this keeps the input's travel in the useful range.
inline float steerLimit(float speedMs) {
  const float r = speedMs / 14.f;
  const float l = 1.f / (1.f + r * r);
  return l > 0.15f ? l : 0.15f;
}

// the lowest of the body over the ground (m)
inline float floorOf(const RaceCarSpec& s) {
  const float own = 0.45f * s.tyre.radius, down = s.travel + 0.01f;
  return s.bodyUp + (s.clearance >= 0.f ? s.clearance : s.openWheels ? 0.05f : own > down ? own : down);
}

struct WheelState {
  V3 contact{0, 0, 0}, centre{0, 0, 0};
  float compression = 0, omega = 0, spinAngle = 0, steerAngle = 0, load = 0;
  float brakeTempC = 40.f;
  float water = 0.f;  // how deep it stands in water (m)
  float stirW = 0.f;  // power lost to the water or mud here, by the wheel and the quarter of the body over it (W)
  float bog = 0.f;    // and in liquid mud
  float clog = 0.f;   // how full of mud its tread is, 0..1
  float tyreDirt = 0.f;
  TyreHeat heat;  // tread and carcass temperature, wear
  float pressureBar = 0.f, pressureOff = 0.f;  // gauge, now; and against the design pressure (0.1: 10% over)
  TyreForce f;
  SurfaceType surface = SurfaceType::Tarmac;
  Surface ground = race::surface(SurfaceType::Tarmac);  // its figures here (a stage's blend into each other)
  float mud = 0.f;  // 0..1
  bool grounded = false;
};

class Ruts;
class RaceCar {
 public:
  RaceCar(const RaceCarSpec&, const es::EngineSpec&, const es::CarSpec& gearbox, const Ground&,
          const es::TurboSpec& turbo = {});
  void setManifoldVolume(float m3) { core_.setManifoldVolume(m3); }
  void reset(V3 groundPos, float heading);
  // set the body's velocity, wheels rolling with it (tests; a respawn with speed)
  void setVelocity(V3 v);
  // (checks: raise the car, set it turning, let a tyre down)
  // the air past the body (slower in another car's wake) and the area it drags on, m² (for the sound)
  float airSpeed() const { return len(vel_) * std::sqrt(std::max(slipDrag_, 0.f)); }
  float dragArea() const { return spec_.cdA + damage_.extraDrag(); }
  float frontal() const { return 0.85f * spec_.boxSize.y * spec_.boxSize.z; }  // m2 (0.85 of its box: a prior)
  // drag area gained or lost to the cars beside it (Air.h, sideAir), m2
  void setSideAir(float dCdA) { sideCdA_ = dCdA; }
  float sideDrag() const { return sideCdA_; }
  // a single-seater's downforce now, against what it gives standing as built on a flat road (1 for the others)
  float downforceShare() const { return spec_.openWheels ? GroundAero::front(aero_.now(), 1.f, 1.f) + GroundAero::rear(aero_.now(), 1.f, 1.f) : 1.f; }
  float frontAir() const { return slipDfF_; }  // the share of its front downforce another car's wake leaves it
  void lift(float h) { pos_.z += h; }
  void spin(V3 w) { angVel_ = w; }
  void deflate(int wheel) { damage_.deflate(wheel); }
  // how wet the circuit is: 0 dry .. 1 a standing film in the rain (Surface.h)
  void setWetness(float w) { for (int i = 0; i < 4; ++i) setWheelWetness(i, w); }
  float wetness() const { return 0.25f * (wheelWet_[0] + wheelWet_[1] + wheelWet_[2] + wheelWet_[3]); }
  // the road under one tyre (0 dry .. 1 the texture full)
  void setSoak(float k) { soak_ = k; }  // how far rain has softened a stage's ground, 0..1
  void setWheelWetness(int i, float w) { roadWet_[i] = w; wheelWet_[i] = w > drip_[i] ? w : drip_[i]; }
  void setRuts(Ruts* r) { ruts_ = r; }  // soft ground that keeps what wheels do to it (a 4x4 course's); one car's at a time
  float wheelWetness(int i) const { return wheelWet_[i]; }
  void setAirAndRoad(AirAndRoad a) { heatOf_ = a; }  // how warm they are (the tyres')
  void setRain(float mmH) { rainMmH_ = mmH; }  // falling now (it washes the car)
  const CarDirt& dirt() const { return dirt_; }
  void setDirt(const CarDirt& d) { dirt_ = d; }  // (checks)
  // a share of each tyre's grip taken by something on the road under it (oil,
  // Oil.h); 1 clean
  void setWheelGrip(int i, float k) { wheelGrip_[i] = k; }
  // aerodynamic slipstream / dirty-air multipliers from cars ahead (Field::step)
  void setSlipstream(float dragK, float frontDfK, float rearDfK = -1.f) {
    slipDrag_ = dragK;
    slipDfF_ = frontDfK;
    slipDfR_ = rearDfK < 0.f ? frontDfK : rearDfK;
  }
  float alignTorqueNm() const {
    const float mechTrail = spec_.tyre.radius * std::sin(spec_.casterDeg * 0.01745329f);
    return (w_[0].f.mz + w_[1].f.mz) + (w_[0].f.fy + w_[1].f.fy) * mechTrail;
  }
  // a force from outside (another car's contact, Contact.h) acting at a world
  // point during the next step; cleared after it
  void addExternalForce(V3 f, V3 atWorld) { extF_ += f; extT_ += cross(atWorld - pos_, f); }
  // damage (Damage.h): a blow at a world point, pushing along dirWorld (into
  // the car), closing at `speed` (m/s); soft < 1 for a cushioned hit
  void impact(V3 atWorld, V3 dirWorld, float speed, float soft = 1.f);
  // the blows so far, for the sound: those within 20 ms are one, the hardest's (damage switched off or not)
  const es::Blow& blow() const { return blow_; }
  // the metal rubbed along tarmac or concrete since last asked
  Rub takeRub() { const Rub r = rub_; rub_ = {}; rubMost_ = 0.f; return r; }
  // the obstacle (Ground::obstacles) it last knocked down, once; -1 none
  int takeKnocked() { const int k = knocked_; knocked_ = -1; return k; }
  const Damage& damage() const { return damage_; }
  // the tree its winch would be hooked to: stout, ahead and within the rope's 28 m; false: none
  bool anchorAhead(const Ground&, V3& at) const;
  // the winch's rope: hooked to a point, slack until it is wound in; let go
  bool hook(V3 anchor);
  void unhook() { hooked_ = false; ropePull_ = 0.f; }
  bool hooked() const { return hooked_; }
  V3 ropeFrom() const { return pos_ + rot_.rotate({0.5f * spec_.boxSize.x + 0.05f, 0.f, 0.62f + spec_.modelZ()}); }
  V3 ropeTo() const { return anchor_; }
  float ropePull() const { return ropePull_; }  // N
  // all four tyres let down or pumped up, by so many bar cold; how far off the setup's they may go
  static constexpr float kLetDown = -1.3f, kPumpUp = 0.4f;
  void addPressure(float bar);
  float coldBar() const { return spec_.pressure.coldBar + spec_.pressureAdjF; }
  bool drowned() const { return drownT_ > 0.f; }  // its engine has drawn in water, and stands
  float flooded() const { return flood_; }        // how much of what its body kept out is in it, 0..1
  bool takeLoose(Loose& l) { return damage_.takeLoose(l); }  // (Damage.h: a piece knocked off)
  bool takeGlass(Pane& p) { return damage_.takeGlass(p); }
  void puncture(int wheel) { if (damageOn) damage_.deflate(wheel); }
  // something loose in the air has struck it, at a point in the world
  void struckBy(V3 at, float speed, float kilos, float wide);
  void repair() { damage_.repair(); battery_.charge(); units_ = {}; }
  bool damageOn = true;
  // aheadPa: pressure ahead of the throttle (atmospheric, or the turbo's charge
  // pressure read back from the Synth)
  void step(const RaceInput&, float dt, float aheadPa = 101325.f);

  V3 pos() const { return pos_; }
  Quat rot() const { return rot_; }
  V3 vel() const { return vel_; }
  V3 angVel() const { return angVel_; }
  // the direction the front axle is travelling, against the body's heading
  // (radians, + to the left); near 0 below walking pace
  float frontTravelAngle() const;
  // the steering aid's counter-steer, as a share of full lock: 70% of the
  // body's slip angle beyond 3° (none in normal cornering, where the car's own
  // understeer keeps it straight; all of it, lagged, over-corrected into a
  // tank-slapper under braking)
  float steerCentre() const;
  // the steering aid (input, not physics): the driver's -1..1 adds to the
  // counter-steer up to the steer of a corner at 85% of the tyres' grip
  // (geometry L·κ, the front tyres' slip and what the steering compliance
  // takes back), so full input corners near the limit at any speed without
  // passing it; at walking pace it fades to plain lock (narrowed by steerLimit)
  float steerFor(float driver) const;
  float rackAngle() const { return rack_; }      // the front wheels' angle as the steering has it, rad, + left (no arm bent, no Ackermann)
  float steerAsked() const { return rack_ / (spec_.maxSteerDeg * 0.01745329f); }  // the same as a share of full lock: the last step's input
  float rackSpeed() const { return rackSpeed_; }  // how fast that turns, rad/s, over the last 50 ms
  // the lateral acceleration (m/s²) the tyres' peak friction allows at speed v
  // (m/s) on a surface of the given grip: the car's weight plus its downforce
  float gripAccel(float v, float grip = 1.f) const;
  // the cornering acceleration the road under the car allows a turn to `side`
  // (+ left): gripAccel, with the load and the slope a banking (or a crest or
  // a dip) puts under it
  float cornerAccel(float v, float grip, float side) const;
  const WheelState& wheel(int i) const { return w_[i]; }  // 0 FL, 1 FR, 2 RL, 3 RR
  V3 hardpoint(int i) const { return hp_[i]; }            // body frame, from the CoM
  float engineRpm() const;
  float throttle() const { return throttle_; }
  // what the engine is heard to do: the pedal's opening, but for a gear change, when the gearbox's control or the driver's foot works it:
  // closed for a change up (or held open and cut), opened for a change down
  float heardThrottle() const { return heard_; }
  // for a turbo that has no model of its own (BoostLag): anti-lag keeps 0.6 of its boost (what TurboModel keeps, a second after the foot is off)
  float boostThrottle() const { return eng_.antiLag ? 0.6f : throttle_; }
  bool shiftCut() const { return cue_.on && cue_.cut; }
  bool brakeLight() const { return brakeLight_; }
  int gear() const { return gear_; }
  float speedMs() const;
  float clutch() const { return clutchEff_; }
  // the body touching the ground (rolled over, or bottomed out)
  bool bodyOnGround() const { return bodyDown_; }
  bool lowRange() const { return low_; }
  // an electric car: its battery, and its motors' torque (+ driving, - regenerating, brake pedal included)
  bool electric() const { return engineSpec_.motor.fitted; }
  // the pedal that asks for this share of the drive there is, now: an electric car's asks for a speed (EngineCore::coastPedal), others' for the share itself
  float pedalFor(float share) const {
    if (!electric()) return std::clamp(share, 0.f, 1.f);
    const float rest = core_.coastPedal(engineRpm());
    return share > 0.f ? rest + (1.f - rest) * std::min(share, 1.f) : 0.f;
  }
  const Battery& battery() const { return battery_; }
  const DriveUnits& driveUnits() const { return units_; }
  float motorTorqueNm() const { return motorNm_; }
  bool clutchLocked() const { return locked_; }
  bool tractionCutting() const { return tcOut_ < 0.98f; }
  // the share of its torque that traction and stability control take from the engine (starting off, the clutch does it)
  float torqueLeftOut() const { return electric() ? 0.f : 1.f - std::min(launching_ ? 1.f : tcOut_, escCut_); }
  bool stabilityActive() const { return escOn_; }
  bool absActive() const { return std::min({absK_[0], absK_[1], absK_[2], absK_[3]}) < 0.95f; }
  // about how fast it goes on the level: full power against the air and the tyres, or the top gear's redline
  float topSpeedMs() const;
  float peakPowerW() const { return peakPowerW_; }
  const es::EngineCoreOut& engine() const { return eng_; }
  float redlineRpm() const { return engineSpec_.redlineRpm; }
  // overall ratio (gearbox and final drive) of a gear; 0 past the top gear
  float gearRatio(int g) const { return ratio(g); }
  // where full-load brake power peaks (the start of the tachometer's shift zone)
  float peakPowerRpm() const { return peakPowerRpm_; }
  const RaceCarSpec& spec() const { return spec_; }

 private:
  RaceCarSpec spec_;
  es::EngineSpec engineSpec_;
  es::CarSpec box_;
  const Ground* ground_;
  Ruts* ruts_ = nullptr;
  float float_[4] = {1.f, 1.f, 1.f, 1.f};  // how much better it stays on top of soft ground than at its design pressure
  float fresh_[4] = {1.f, 1.f, 1.f, 1.f};  // how much of its soft ground each wheel is the first to press down
  es::EngineCore core_;
  float peakPowerRpm_ = 0, peakPowerW_ = 0;
  float roadWet_[4] = {0, 0, 0, 0}, drip_[4] = {0, 0, 0, 0};  // the road's water under each wheel; what it has brought from a ford
  float wheelWet_[4] = {0, 0, 0, 0}, soak_ = 0.f;
  AirAndRoad heatOf_{kAirC, kRoadC};
  float rainMmH_ = 0.f;
  CarDirt dirt_;
  float wheelGrip_[4] = {1, 1, 1, 1};
  float fxFilt_[4] = {0, 0, 0, 0};
  // a rear wheel's steer (rad, + left) from its bushes: into the turn under Fy, toe-in under drive
  float bushToe(int i) const {
    const float in = i % 2 == 0 ? -1.f : 1.f;  // (a left wheel toes in to the right)
    return (spec_.rearLatToeDegPerKN * fyApplied_[i] + in * spec_.rearLongToeDegPerKN * fxFilt_[i]) * 1e-3f * 0.01745329f;
  }
  float kpF_ = 0.1f, tanApF_ = 0.15f, kpR_ = 0.1f, tanApR_ = 0.15f;
  float sideCdA_ = 0.f;
  GroundAero aero_;  // (a single-seater's)
  float slipDrag_ = 1.f, slipDfF_ = 1.f, slipDfR_ = 1.f;
  es::EngineCoreOut eng_;
  V3 pos_, vel_, angVel_;
  Quat rot_;
  V3 inertia_;  // body-frame diagonal
  Damage damage_;
  V3 anchor_{0, 0, 0};
  float ropeOut_ = 0.f, ropePull_ = 0.f;
  bool hooked_ = false;
  float drownT_ = 0.f, gulp_ = 0.f, flood_ = 0.f;
  bool walled_ = false, bodyDown_ = false, low_ = false;
  uint64_t bodyPts_ = 0;                  // which of the body's points are on the ground
  bool atStop_[4] = {false, false, false, false};  // wheels on their bump stops
  Battery battery_;
  DriveUnits units_;
  float rack_ = 0.f, rackSpeed_ = 0.f;
  float motorNm_ = 0.f, brakeRegen_ = 0.f;  // N·m at the motors; the share of the pedal's braking they do
  float effSign_ = 1.f;  // which way the driveline last carried power (its losses)
  // what the body is against (Ground::obstacles), and which way each pushes it, in the car's frame
  struct Struck { int which = -1; float nx = 0.f, ny = 0.f; };
  static constexpr int kStruck = 4;
  Struck struck_[kStruck];
  int struckN_ = 0;
  bool brakeLight_ = false;
  float hold_ = 0.f;  // one-pedal driving: the brakes holding the car at rest
  es::Blow blow_;
  Rub rub_;
  float rubMost_ = 0.f;
  void rubbed(V3 at, V3 vel, V3 out, float force, float dt);
  float sinceBlow_ = 1.f;
  int knocked_ = -1;  // touching the barrier last step (an impact is its first touch)
  V3 extF_{0, 0, 0}, extT_{0, 0, 0};  // addExternalForce, for the next step
  TyreParams tyreRear_;  // spec.tyre with the rear's nominal load
  V3 hp_[4];    // suspension hardpoints, body frame relative to the CoM
  float k_[4], c_[4], c0_[4], cMax_;
  float susp_[4] = {0, 0, 0, 0};     // the suspension's compression now
  float wheelV_[4] = {0, 0, 0, 0};   // each wheel's own speed along the car's up axis
  float mu_ = 0, tyreRest_[4];       // a wheel's mass; its tyre's squash at rest
  float fyApplied_[4] = {};
  float stickX_[4] = {}, stickY_[4] = {};  // a standing tyre's tread, deflected (m)
  float drive_[4] = {};  // torque fraction per wheel through the differentials
  WheelState w_[4];
  float omegaE_;
  float clutchCap_;
  float creep_ = 0;         // how far the clutch is let up to creep, 0..1
  bool launching_ = false;  // the anti-stall clutch is slipping for a launch
  bool locked_ = false;
  int gear_ = 1;
  float throttle_ = 0, clutchEff_ = 1, tcCut_ = 1, tcOut_ = 1, autoClutch_ = 0, shiftT_ = 0;
  float loadShare_ = 1, bankSin_ = 0;  // (cornerAccel)
  struct { bool on = false, cut = false, up = false; float throttle = 0; } cue_;  // (heardThrottle)
  float heard_ = 0;
  float escCut_ = 1;
  float centreF_ = 0;   // the steering aid's lagged centre (steerCentre)
  float bias_ = 0.62f;  // brake share on the front axle    // ESC's share of engine torque let through
  bool escOn_ = false;
  V3 slideVel_{0, 0, 0}, slideAcc_{0, 0, 0};  // the velocity a step ago and its smoothed rate, for slideLead
  float absK_[4] = {1, 1, 1, 1};  // ABS: share of brake pressure let through per wheel
  static constexpr float kShiftTime = 0.2f;  // clutch open, rev-match, clutch closed
  float ratio(int gear) const;
};

}  // namespace race
