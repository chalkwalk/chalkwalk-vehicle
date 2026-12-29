#pragma once
// What cars do to each other's air: the tow behind one, and the drag traded between two side by side.
#include <algorithm>
#include <cmath>

namespace race {

// The share of its speed the air has lost, averaged over a car `gap` metres behind the tail of one whose drag
// area is cdA (m2), `aside` metres to the side of its path
float wakeDeficit(float cdA, bool openWheels, float gap, float aside);

// Side by side ("side drafting"): the drag coefficient a car gains (+) or loses from another beside it.
// `ahead`: how far its middle is ahead of the other's, in car lengths; `gap`: the clear space between their
// sides, in car widths. The nose of the car behind piles air up against the tail of the one ahead, which
// drags far more; the one behind is partly sheltered. Two sources, which agree on the size:
// - Gan, Fong and Ng, CFD Letters 12(7), 2020, fig. 19: a stock car, Cd 0.374, half a length ahead drags 1.61,
//   1.50 and 1.41 times as much at gaps of 0.125, 0.25 and 0.375 widths; the one behind 0.85 (computed).
// - Uystepruyst and Krajnovic, arXiv 1511.06220, figs. 9-10, with Noger et al.'s wind tunnel: a plain body
//   without a spoiler gains 0.155, 0.105 and 0.085 at 0.25, 0.5 and 0.7 widths, and loses up to 0.07 behind.
// The curve along the cars is between the two; how it dies away past 0.7 widths is a prior.
inline float sideAir(float ahead, float gap) {
  if (ahead <= -2.f || ahead >= 1.5f || gap > 3.f) return 0.f;
  static constexpr float k[15] = {0.f, -0.05f, -0.1f, -0.2f, -0.35f, -0.42f, -0.42f, -0.3f, 0.15f, 0.85f, 1.f, 0.9f, 0.5f, 0.15f, 0.f};
  const float u = (ahead + 2.f) * 4.f;
  const int i = std::min(int(u), 13);
  const float f = u - float(i);
  return 0.24f * std::exp(-std::max(gap, 0.f) / 0.62f) * (k[i] * (1.f - f) + k[i + 1] * f);
}

}  // namespace race
