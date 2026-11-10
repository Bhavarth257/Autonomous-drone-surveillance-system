#include "follow_mission/occupancy_map.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace follow_mission {

OccupancyMap::OccupancyMap(double n_min, double e_min, double size_n, double size_e, double top_alt,
                           double res, double floor_alt)
    : n0_(n_min),
      e0_(e_min),
      res_(res),
      floor_alt_(floor_alt),
      nx_(int(std::ceil(size_n / res))),
      ny_(int(std::ceil(size_e / res))),
      nz_(int(std::ceil(top_alt / res))),
      static_(size_t(nx_) * ny_ * nz_, 0),
      dyn_expiry_(size_t(nx_) * ny_ * nz_, -1.f) {}

GridIndex OccupancyMap::index(const Vec3 &p) const {
  return {int(std::floor((p.x - n0_) / res_)), int(std::floor((p.y - e0_) / res_)),
          int(std::floor(-p.z / res_))};
}

Vec3 OccupancyMap::center(const GridIndex &g) const {
  return {n0_ + (g.i + 0.5) * res_, e0_ + (g.j + 0.5) * res_, -(g.k + 0.5) * res_};
}

bool OccupancyMap::in_bounds(const GridIndex &g) const {
  return g.i >= 0 && g.i < nx_ && g.j >= 0 && g.j < ny_ && g.k >= 0 && g.k < nz_;
}

bool OccupancyMap::in_bounds_xy(const Vec3 &p) const {
  const GridIndex g = index(p);
  return g.i >= 0 && g.i < nx_ && g.j >= 0 && g.j < ny_;
}

void OccupancyMap::add_building(const Building &b, double margin_xy, double margin_z) {
  const double top = b.height + margin_z;
  for (int k = 0; k < nz_; ++k) {
    if ((k + 0.5) * res_ > top) break;
    for (int j = 0; j < ny_; ++j) {
      const double e = e0_ + (j + 0.5) * res_;
      if (e < b.e_min - margin_xy || e > b.e_max + margin_xy) continue;
      for (int i = 0; i < nx_; ++i) {
        const double n = n0_ + (i + 0.5) * res_;
        if (n < b.n_min - margin_xy || n > b.n_max + margin_xy) continue;
        uint8_t &c = static_[flat({i, j, k})];
        c |= kInflated;
        if (n >= b.n_min && n <= b.n_max && e >= b.e_min && e <= b.e_max && (k + 0.5) * res_ <= b.height)
          c |= kSolid;
      }
    }
  }
}

void OccupancyMap::add_dynamic(const Vec3 &p, double inflate, double expiry) {
  // (n, e, z) - (r, r, -r) is south-west and lower (NED z grows downward).
  const GridIndex lo = index(p - Vec3{inflate, inflate, -inflate});
  const GridIndex hi = index(p + Vec3{inflate, inflate, -inflate});
  for (int k = std::max(0, lo.k); k <= std::min(nz_ - 1, hi.k); ++k)
    for (int j = std::max(0, lo.j); j <= std::min(ny_ - 1, hi.j); ++j)
      for (int i = std::max(0, lo.i); i <= std::min(nx_ - 1, hi.i); ++i) {
        float &e = dyn_expiry_[flat({i, j, k})];
        e = std::max(e, float(expiry));
      }
}

bool OccupancyMap::occupied(const GridIndex &g, double now, bool use_dynamic) const {
  const double alt = (g.k + 0.5) * res_;
  if (g.k < 0 || g.k >= nz_ || alt < floor_alt_) return true;
  if (g.i < 0 || g.i >= nx_ || g.j < 0 || g.j >= ny_) return false;  // off-map: no data
  const size_t f = flat(g);
  return (static_[f] & kInflated) || (use_dynamic && dyn_expiry_[f] > now);
}

bool OccupancyMap::is_free(const Vec3 &p, double now, bool use_dynamic) const {
  return !occupied(index(p), now, use_dynamic);
}

template <typename Fn>
void OccupancyMap::traverse(const Vec3 &a, const Vec3 &b, Fn &&visit) const {
  // Amanatides-Woo 3D DDA over grid coordinates (north, east, altitude).
  const double ga[3] = {(a.x - n0_) / res_, (a.y - e0_) / res_, -a.z / res_};
  const double gb[3] = {(b.x - n0_) / res_, (b.y - e0_) / res_, -b.z / res_};
  const double len = (b - a).norm();
  int cell[3], step[3];
  double t_max[3], t_delta[3];
  const int last[3] = {int(std::floor(gb[0])), int(std::floor(gb[1])), int(std::floor(gb[2]))};
  for (int i = 0; i < 3; ++i) {
    cell[i] = int(std::floor(ga[i]));
    const double d = gb[i] - ga[i];
    step[i] = d > 0 ? 1 : (d < 0 ? -1 : 0);
    if (step[i] == 0) {
      t_max[i] = t_delta[i] = std::numeric_limits<double>::infinity();
    } else {
      const double boundary = step[i] > 0 ? cell[i] + 1 : cell[i];
      t_max[i] = (boundary - ga[i]) / d;
      t_delta[i] = std::abs(1.0 / d);
    }
  }
  double t = 0.0;
  while (true) {
    if (!visit(GridIndex{cell[0], cell[1], cell[2]}, t * len)) return;
    if (cell[0] == last[0] && cell[1] == last[1] && cell[2] == last[2]) return;
    const int ax = t_max[0] < t_max[1] ? (t_max[0] < t_max[2] ? 0 : 2) : (t_max[1] < t_max[2] ? 1 : 2);
    t = t_max[ax];
    if (t > 1.0) return;  // numerical guard: end cell reached through a tie
    cell[ax] += step[ax];
    t_max[ax] += t_delta[ax];
  }
}

bool OccupancyMap::segment_free(const Vec3 &a, const Vec3 &b, double now, bool use_dynamic,
                                double escape) const {
  // Exact cell traversal, so any sub-segment of a free segment is free too.
  // Escape is for getting out of occupied space the segment starts in: only
  // the unbroken occupied run from `a`, and only up to `escape` metres of it.
  // Once in a free cell, every occupied cell blocks. Buildings always block.
  bool ok = true;
  bool escaping = escape > 0.0 && occupied(index(a), now, use_dynamic);
  traverse(a, b, [&](const GridIndex &g, double dist) {
    if (solid(g)) return ok = false;
    if (!occupied(g, now, use_dynamic)) {
      escaping = false;
    } else if (!escaping || dist > escape) {
      return ok = false;
    }
    return true;
  });
  return ok;
}

bool OccupancyMap::line_of_sight(const Vec3 &a, const Vec3 &b) const {
  bool ok = true;
  traverse(a, b, [&](const GridIndex &g, double) { return ok = !solid(g); });
  return ok;
}

}  // namespace follow_mission
