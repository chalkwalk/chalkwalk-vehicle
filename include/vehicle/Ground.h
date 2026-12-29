#pragma once
// What a car drives on. The physics asks nothing else of a track: give it a height and a surface under a point, and, if there are any, the
// walls and the things that stand about.
#include "vehicle/Math.h"
#include "vehicle/Surface.h"
#include <vector>

namespace race {

struct GroundHit {
  float height = 0;
  V3 normal{0, 0, 1};
  SurfaceType type = SurfaceType::Tarmac;
  float s = 0;        // distance along the centre line
  float lateral = 0;  // signed offset from the centre line, + to the left
  V3 inward{0, 0, 0}; // horizontal unit vector back towards the centre line
  // a stage's ground (Surface.h stageGround): how far from road (0) to verge (1), and how much
  // loose stuff and water gathers here
  bool stage = false;
  float verge = 0, soft = 0;
  float water = 0;    // how deep water stands here (m)
  float bog = 0;      // how deep liquid mud does, over the firm bottom (m)
  bool tyres = false; // Wall: a tyre wall stands in front of the barrier here
};

// a solid thing a car can strike inside the barrier (a countdown board, a
// post): a circle in plan; soft < 1 for one that folds (Damage.h)
struct Obstacle { float x, y, r, soft; };

class Ground {
 public:
  virtual ~Ground() = default;
  virtual GroundHit query(float x, float y) const = 0;
  // what a stage's blended ground (GroundHit::stage) is a blend of
  virtual SurfaceType roadSurface() const { return SurfaceType::Tarmac; }
  // rocks, ledges and deep holes: the wheels feel all round their tread, and the whole belly can touch
  virtual bool rough() const { return false; }
  // banked steeply, and taken flat out: a single-seater stands a little higher for it
  virtual bool banked() const { return false; }
  // walls: false, none anywhere. barrier: how far a wall's face stands from the centre line, on the side of this sign. hardWalls: of
  // concrete or steel, that metal can be rubbed along
  virtual bool walled() const { return false; }
  virtual float barrier(float side) const { (void)side; return 1e9f; }
  virtual bool hardWalls() const { return true; }
  static constexpr float kTyreWall = 0.6f;  // how deep a tyre wall is, in front of a barrier (one row of stacks)
  // the solid things about, and which of them may be within 5 m of a point, by index
  virtual const std::vector<Obstacle>& obstacles() const { static const std::vector<Obstacle> none; return none; }
  virtual const std::vector<int>& obstaclesNear(float x, float y) const { (void)x; (void)y; static const std::vector<int> none; return none; }
};

// an endless level plane of one surface
class FlatGround : public Ground {
 public:
  explicit FlatGround(SurfaceType t = SurfaceType::Tarmac) : type_(t) {}
  GroundHit query(float x, float y) const override { GroundHit h; h.type = type_; h.s = x; h.lateral = y; return h; }
  SurfaceType roadSurface() const override { return type_; }
 private:
  SurfaceType type_;
};

}  // namespace race
