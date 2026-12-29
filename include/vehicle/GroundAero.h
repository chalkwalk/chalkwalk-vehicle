#pragma once
// A single-seater's downforce, part by part (DESIGN §8): the front wing, the floor with its diffuser, and the rear wing. The first two work
// against the ground, so what they give follows the gap that is really under them: a setup's ride height, a dive, a bump, a rut, a kerb.
//
// Sources: 41.3% of the Ferrari F1-2000's downforce came from its floor and diffuser (Peter Wright's figure, as F1 Technical gives it; seen only in
// search results). A wing close to the ground gains much below a fifth of its chord, is best near a tenth (0.09 in one study), and stalls under it
// (Zerihan & Zhang). A diffuser gains as it comes down to a critical height, and loses quickly below (Cooper et al.). All read only as search
// results summarise them: the papers themselves could not be opened.
// Priors: how the rest is shared between the wings, how much each gains, and the lengths the gains fade over.
// No SDL or GL.
#include "vehicle/Math.h"

namespace race {

class Ground;
struct RaceCarSpec;

class GroundAero {
 public:
  static constexpr float kFloor = 0.413f, kFront = 0.27f, kRear = 1.f - kFloor - kFront;  // of the whole, standing as it was built on a flat road
  // what each gives at a gap (m), against what it gives far from the ground
  static float wing(float gap);
  static float floor(float gap);
  // the parts' downforce now, against what they give standing as built (1)
  struct Share { float wing = 1.f, floorFront = 1.f, floorRear = 1.f; };
  // standing on a flat road at this spec's height
  static Share still(const RaceCarSpec&);
  // on the ground there is; x: the front and rear axles' places in the car's frame. The air under the car takes its time to change (its length over its speed)
  void step(const RaceCarSpec&, const Ground&, V3 pos, const M3& rot, float frontX, float rearX, float speed, float dt);
  void reset(const Share& s) { now_ = want_ = s; since_ = 0.f; }
  const Share& now() const { return now_; }
  // on each axle, of a whole of 1, with what is left of each wing. The wings stand beyond the axles, so each lifts the other one a little
  static float front(const Share& s, float frontWing, float rearWing);
  static float rear(const Share& s, float frontWing, float rearWing);

 private:
  Share now_, want_;
  float since_ = 0;
};

}  // namespace race
