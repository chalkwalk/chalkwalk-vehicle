#include "vehicle/Ruts.h"
#include <algorithm>
#include <cmath>

namespace race {
namespace {
int floorDiv(int a, int b) { return a >= 0 ? a / b : -((-a + b - 1) / b); }
long long key(int tx, int ty) { return ((long long)tx * (1LL << 32)) ^ (ty & 0xffffffffLL); }
}  // namespace

float& Ruts::cell(int ix, int iy) {
  const int tx = floorDiv(ix, kTile), ty = floorDiv(iy, kTile);
  return tiles_.try_emplace(key(tx, ty), Tile{}).first->second[size_t((iy - ty * kTile) * kTile + ix - tx * kTile)];
}

float Ruts::at(int ix, int iy) const {
  const int tx = floorDiv(ix, kTile), ty = floorDiv(iy, kTile);
  const auto it = tiles_.find(key(tx, ty));
  return it == tiles_.end() ? 0.f : it->second[size_t((iy - ty * kTile) * kTile + ix - tx * kTile)];
}

float Ruts::press(V3 p, V3 way, float half, float load, float gone, SurfaceType on) {
  const float z1 = first(on) * std::pow(std::clamp(load / 5000.f, 0.f, 3.f), 0.8f), most = deepest(on);
  if (z1 < 1e-4f || gone <= 0.f) return 1.f;
  const float reach = 0.5f * kPatch, beside = half + 0.16f, m = std::max(reach, beside) + kCell;
  const float add = std::pow(z1, kPower) * gone / kPatch;
  const int x0 = int(std::floor((p.x - m) / kCell)), x1 = int(std::floor((p.x + m) / kCell));
  const int y0 = int(std::floor((p.y - m) / kCell)), y1 = int(std::floor((p.y + m) / kCell));
  float sum = 0.f, cells = 0.f, sank = 0.f;
  for (int pass = 0; pass < 2; ++pass)
    for (int iy = y0; iy <= y1; ++iy)
      for (int ix = x0; ix <= x1; ++ix) {
        const float px = (float(ix) + 0.5f) * kCell - p.x, py = (float(iy) + 0.5f) * kCell - p.y;
        const float u = std::fabs(px * way.x + py * way.y), v = std::fabs(px * way.y - py * way.x);
        // (how much of the cell the patch covers)
        const float k = std::clamp((reach - u) / kCell + 0.5f, 0.f, 1.f);
        if (k <= 0.f) continue;
        const float under = k * std::clamp((half - v) / kCell + 0.5f, 0.f, 1.f);
        if (pass == 0 && under > 0.f) {
          float& d = cell(ix, iy);
          const float was = std::max(d, 0.f);
          // (a heap goes first, at once)
          const float now = std::min(std::pow(std::pow(was, kPower) + add * under, 1.f / kPower), std::max(most, was));
          const float fresh = std::pow(std::pow(was, kPower) + std::pow(z1, kPower), 1.f / kPower) - was;
          sum += under * std::min(fresh, most - std::min(was, most)) / z1;
          cells += under;
          sank += now - was;
          d = now;
        } else if (pass == 1 && under <= 0.f && v < beside + 0.5f * kCell && sank > 0.f) {
          // pushed out to the sides: a third of what went down (a prior; the rest is packed)
          float& d = cell(ix, iy);
          if (d <= 0.f) d = std::max(d - 0.33f * k * sank / 6.f, -kHeap);
        }
      }
  changed_ = true;
  return cells > 0.f ? std::clamp(sum / cells, 0.f, 1.f) : 1.f;
}

float Ruts::depth(float x, float y) const {
  if (tiles_.empty()) return 0.f;
  const float fx = x / kCell - 0.5f, fy = y / kCell - 0.5f;
  const int ix = int(std::floor(fx)), iy = int(std::floor(fy));
  const float u = fx - float(ix), v = fy - float(iy);
  return (at(ix, iy) * (1 - u) + at(ix + 1, iy) * u) * (1 - v) + (at(ix, iy + 1) * (1 - u) + at(ix + 1, iy + 1) * u) * v;
}

void Ruts::apply(GroundHit& h, float x, float y, bool walls) const {
  if (tiles_.empty() || !(soft(h.type) || h.stage)) return;  // (a stage's soaked edges: RaceCar presses only where they are soft)
  const float e = 0.5f * kCell, d = depth(x, y);
  const float dx = (depth(x + e, y) - depth(x - e, y)) / (2 * e), dy = (depth(x, y + e) - depth(x, y - e)) / (2 * e);
  if (d == 0.f && dx == 0.f && dy == 0.f) return;
  h.height -= d;
  if (!walls) return;
  const V3 n = h.normal * (1.f / std::max(h.normal.z, 0.2f));
  h.normal = norm(V3{n.x + dx, n.y + dy, 1.f});
}

bool Ruts::window(float x, float y, std::vector<signed char>& out) {
  const int n = kWindow / kTile, tx = int(std::lround(x / (kCell * kTile))) - n / 2, ty = int(std::lround(y / (kCell * kTile))) - n / 2;
  if (!changed_ && (tiles_.empty() || (tx == atX_ && ty == atY_))) return false;
  changed_ = false; atX_ = tx; atY_ = ty;
  out.assign(size_t(kWindow) * kWindow, 0);
  for (int j = 0; j < n; ++j)
    for (int i = 0; i < n; ++i) {
      const auto it = tiles_.find(key(tx + i, ty + j));
      if (it == tiles_.end()) continue;
      const int ox = ((tx + i) % n + n) % n * kTile, oy = ((ty + j) % n + n) % n * kTile;
      for (int r = 0; r < kTile; ++r)
        for (int c = 0; c < kTile; ++c)
          out[size_t((oy + r) * kWindow + ox + c)] = (signed char)std::lround(std::clamp(it->second[size_t(r * kTile + c)] / kScale, -1.f, 1.f) * 127.f);
    }
  return true;
}

}  // namespace race
