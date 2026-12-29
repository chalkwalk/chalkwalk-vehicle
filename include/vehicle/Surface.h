#pragma once

namespace race {

// Dirt: a graded gravel road (a rally stage's surface), compacted with loose
// stones on top, unlike a gravel trap's deep loose bed
// Painted: the tarmac behind an inside kerb, painted; off the track by the rules.
// Bonded: the edge of a gravel trap sprayed with resin, so that cars running wide do not drag stones
// on to the road (Zandvoort 2022: one metre of it, "slippery and bumpy", "its roughness means it will
// still slow cars down": racefans.net, autosport.com)
// Snow: a winter stage's road, ploughed and packed hard; DeepSnow: what lies beside it and in the banks the plough throws up
enum class SurfaceType { Tarmac, Kerb, Grass, Gravel, Wall, Dirt, Bonded, Painted, Snow, DeepSnow, Sand, Mud, Rock };

// grip: factor on the tyre's peak friction; rollRes: rolling-resistance
// coefficient; bumpAmp/bumpPitch: the surface's small-scale unevenness (m).
// Priors from typical published friction and rolling-resistance tables
// (dry asphalt μ ≈ 1 for a performance tyre; grass 0.4-0.6; loose gravel
// 0.35-0.5 with high rolling resistance), to calibrate later (A2).
// loose: how far the tyre's force curve takes a loose surface's shape (0
// sealed .. 1 a deep loose bed). On gravel, sand or soft ground the tread
// ploughs the surface: the force peaks at a much larger slip and hardly
// falls past it, so a locked or sliding wheel keeps most of its grip (Wong,
// Theory of Ground Vehicles, ch. 1 and 2; the reason rally cars are driven
// sideways and ABS lengthens stops on gravel). How much, per surface, is a
// prior (Tyre.h onSurface)
// sinkDrag: dimensionless loose-soil/gravel ploughing drag coefficient at a
// reference speed of 20 m/s, growing as |v|^1.5 (Wong ch. 2).
struct Surface {
  SurfaceType type;
  float grip, rollRes, bumpAmp, bumpPitch;
  float loose = 0.f;
  float sinkDrag = 0.f;
};

inline const Surface& surface(SurfaceType t) {
  static const Surface s[] = {
      {SurfaceType::Tarmac, 1.00f, 0.012f, 0.000f, 1.0f, 0.f, 0.000f},
      {SurfaceType::Kerb, 0.85f, 0.015f, 0.012f, 0.45f, 0.f, 0.000f},
      {SurfaceType::Grass, 0.50f, 0.060f, 0.015f, 1.7f, 0.3f, 0.035f},
      {SurfaceType::Gravel, 0.45f, 0.200f, 0.006f, 0.3f, 1.0f, 0.160f},
      {SurfaceType::Wall, 0.50f, 0.060f, 0.015f, 1.7f, 0.3f, 0.035f},
      // a graded gravel road: peak friction ~0.6 of dry asphalt's for a road
      // tyre (road friction tables put dry gravel at 0.5-0.7), rolling
      // resistance ~0.02-0.03; ruts and stones a few mm; compacted, so less
      // loose than a gravel trap's bed (priors, A2)
      {SurfaceType::Dirt, 0.62f, 0.025f, 0.008f, 0.55f, 0.4f, 0.018f},
      // no measurement found (priors): round stones under a smooth film of resin, held fast: more
      // grip than the loose bed, less than a kerb, and nothing to plough
      {SurfaceType::Bonded, 0.70f, 0.030f, 0.010f, 0.4f, 0.f, 0.000f},
      // FIA standard 3503-2019 (paints for motor racing circuits), 5.7.3: the paint's wet skid resistance is to be within
      // -5 and +10 of the bare asphalt's beside it, on a scale where good asphalt has some 60: taken as the tarmac's own
      {SurfaceType::Painted, 1.00f, 0.012f, 0.000f, 1.0f, 0.f, 0.000f},
      // packed snow under a winter tyre: about 0.40 (Lund University's friction measurements,
      // lup.lub.lu.se 8627412); studs, Tyre.h snowBite. The rest are priors: it drags like a firm dirt road, and lets
      // go more suddenly than gravel (Pirelli's rally engineers: "like an on-and-off switch"), so it is less loose
      {SurfaceType::Snow, 0.40f, 0.025f, 0.006f, 0.8f, 0.15f, 0.008f},
      // no measurement found (priors): soft snow to the hubs, ploughed as a gravel trap's bed is
      {SurfaceType::DeepSnow, 0.32f, 0.120f, 0.012f, 1.7f, 0.8f, 0.150f},
      // a 4x4 course's. No table of measurements could be reached, so all are priors but the mud's rolling resistance, from
      // Caterpillar's haul roads (8 % on soft rutted dirt 100 mm deep, 14 % at 200 mm); dry sand is a gravel trap's stones,
      // a little firmer; bare rock grips as a rough old road does
      {SurfaceType::Sand, 0.50f, 0.150f, 0.010f, 0.9f, 0.9f, 0.120f},
      {SurfaceType::Mud, 0.36f, 0.110f, 0.010f, 0.7f, 0.9f, 0.100f},
      {SurfaceType::Rock, 0.80f, 0.018f, 0.004f, 0.3f, 0.f, 0.000f},
  };
  return s[int(t)];
}

// A stage's ground where road and verge run into each other. verge: 0 the road .. 1 grass;
// soft: how much of the loosened fines and the water gathers here (the gutter, the ditch, the
// ruts; Track::query); soak: how far rain has softened the ground, 0 .. 1.
// Dry, the soft places are only looser. Soaked, they are mud. Rolling resistance: Caterpillar's
// table for tyres on haul roads gives 2.5% on a firm maintained road (the stage's own figure),
// 8% on soft rutted dirt sunk 100 mm, 14% at 200 mm; 11% here for the worst. The rest are priors:
// mud keeping 0.7 of the wet road's grip, the ploughing drag, how much looser it is.
// road: what the stage's road is made of. Tarmac has loose stuff on it only where cars drag it from the
// verge; snow has none, and no mud.
inline Surface stageGround(float verge, float soft, float soak, SurfaceType road = SurfaceType::Dirt) {
  const Surface &d = surface(road), &g = surface(road == SurfaceType::Snow ? SurfaceType::DeepSnow : SurfaceType::Grass);
  auto mix = [](float a, float b, float k) { return a + (b - a) * k; };
  Surface s = verge < 0.5f ? d : g;
  s.grip = mix(d.grip, g.grip, verge);
  s.rollRes = mix(d.rollRes, g.rollRes, verge);
  s.loose = mix(d.loose, g.loose, verge);
  s.sinkDrag = mix(d.sinkDrag, g.sinkDrag, verge);
  if (road == SurfaceType::Snow) return s;
  const bool hard = road == SurfaceType::Tarmac;
  const float mud = soft * soak, stones = soft * (1.f - soak);
  s.grip *= 1.f - 0.3f * mud;
  if (hard) s.grip *= 1.f - 0.35f * stones * (1.f - verge);  // (gravel on tarmac rolls under the tread: down to loose gravel's own grip, a prior)
  s.rollRes = mix(s.rollRes + 0.015f * stones, 0.11f, hard ? mud * verge : mud);  // (on tarmac a film of it, nothing to sink into)
  s.loose = mix(s.loose + 0.2f * stones, 0.75f, mud);
  s.sinkDrag = mix(s.sinkDrag, 0.10f, hard ? mud * verge : mud);
  return s;
}

// The share of a surface's dry grip left when wet (wetness 0 dry .. 1 standing
// film in the rain), at `speed` (m/s) over the ground. Wet asphalt's peak
// friction is 0.5-0.7 against 0.8-0.9 dry for a treaded tyre (Wong, Theory of
// Ground Vehicles, 4th ed., table 1.3): ~0.72 at low speed, falling as the film
// has less time to clear, to ~0.52 by 130 km/h (the fall of wet skid
// resistance with speed in road surveys; its rate is a prior). A slick has no
// grooves to clear the water: less, falling faster toward aquaplaning (a prior).
// Painted kerbs and grass turn slippery; gravel drains (priors).
inline float wetGrip(SurfaceType t, float wetness, float speed, bool slick) {
  if (wetness <= 0.f) return 1.f;
  const float v = speed < 0.f ? -speed : speed;
  const float x = v / 36.f < 1.f ? v / 36.f : 1.f;
  float ratio = 1.f;
  switch (t) {
    case SurfaceType::Tarmac: case SurfaceType::Painted: ratio = slick ? 0.55f - 0.25f * x : 0.72f - 0.20f * x; break;
    case SurfaceType::Kerb: ratio = slick ? 0.40f : 0.55f; break;
    case SurfaceType::Grass: case SurfaceType::Wall: ratio = 0.60f; break;
    case SurfaceType::Gravel: ratio = 0.90f; break;
    case SurfaceType::Bonded: ratio = 0.65f; break;  // (smooth resin, but the water drains between the stones)
    case SurfaceType::Dirt: ratio = 0.80f; break;  // a wet gravel road: some mud (prior)
    case SurfaceType::Snow: ratio = 0.70f; break;  // (at the thaw a film of water lies on it: a prior)
    case SurfaceType::DeepSnow: case SurfaceType::Sand: break;
    case SurfaceType::Mud: case SurfaceType::Rock: ratio = 0.75f; break;
  }
  const float w = wetness > 1.f ? 1.f : wetness;
  return 1.f - w * (1.f - ratio);
}

inline bool sealed(SurfaceType t) {
  return t == SurfaceType::Tarmac || t == SurfaceType::Kerb || t == SurfaceType::Bonded || t == SurfaceType::Painted;
}

inline const char* surfaceName(SurfaceType t) {
  static const char* n[] = {"tarmac", "kerb", "grass", "gravel", "wall", "gravel road", "glued gravel", "painted tarmac", "packed snow", "deep snow", "sand", "mud", "rock"};
  return n[int(t)];
}

}  // namespace race
