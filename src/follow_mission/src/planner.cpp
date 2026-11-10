#include "follow_mission/planner.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>

namespace follow_mission {

namespace {
// Time inside occupied cells counts this many times over, so a start inside a
// margin or a fresh detection leaves by the nearest edge, not the fastest line.
constexpr float kOccupiedCost = 10.f;
// Share of the acceleration budget used to slow for a corner. The rest is left
// for steering, which draws on the same limit.
constexpr double kCornerBrakeShare = 0.6;
}  // namespace

TimeAStar::TimeAStar(const OccupancyMap &map, PlannerLimits lim, size_t max_expansions,
                     double escape_radius)
    : map_(map), lim_(lim), max_expansions_(max_expansions), escape_radius_(escape_radius) {
  const size_t n = size_t(map.nx()) * map.ny() * map.nz();
  g_.resize(n);
  parent_.resize(n);
  stamp_.assign(n, 0);
  closed_.assign(n, 0);
}

double TimeAStar::move_time(const Vec3 &a, const Vec3 &b) const {
  const Vec3 d = b - a;
  const double t_xy = d.norm_xy() / lim_.v_xy;
  const double t_z = d.z < 0 ? -d.z / lim_.v_up : d.z / lim_.v_down;  // NED: -z is climb
  return std::max(t_xy, t_z);
}

bool TimeAStar::blocked(const GridIndex &g, const Vec3 &start, double now, bool from_occupied) const {
  if (!map_.occupied(g, now)) return false;
  // Occupied: crossable only while still getting out of the occupied space the
  // start is in, so once in a free cell a path can never go back in. Close to
  // the start only; never a building, never near the ground.
  if (!from_occupied) return true;
  const Vec3 c = map_.center(g);
  return map_.solid(g) || (c - start).norm() > escape_radius_ || -c.z < 0.5;
}

PlanResult TimeAStar::plan(const Vec3 &start, const Vec3 &goal, double now) {
  PlanResult res;
  const GridIndex s = map_.index(start), t = map_.index(goal);
  if (!map_.in_bounds(s) || !map_.in_bounds(t) || map_.occupied(t, now)) return res;

  ++run_;
  const auto visit = [&](size_t f) {
    if (stamp_[f] != run_) {
      stamp_[f] = run_;
      g_[f] = std::numeric_limits<float>::infinity();
      parent_[f] = -1;
      closed_[f] = 0;
    }
  };
  using Item = std::pair<float, int32_t>;
  std::priority_queue<Item, std::vector<Item>, std::greater<Item>> open;

  const size_t sf = map_.flat(s), tf = map_.flat(t);
  const Vec3 tc = map_.center(t);
  visit(sf);
  g_[sf] = 0.f;
  open.push({float(move_time(map_.center(s), tc)), int32_t(sf)});

  const int nx = map_.nx(), ny = map_.ny();
  const auto unflat = [&](size_t f) {
    return GridIndex{int(f % nx), int((f / nx) % ny), int(f / (size_t(nx) * ny))};
  };

  while (!open.empty() && res.expansions < max_expansions_) {
    const auto [fcost, cur] = open.top();
    open.pop();
    if (closed_[cur]) continue;
    closed_[cur] = 1;
    ++res.expansions;
    if (size_t(cur) == tf) break;

    const GridIndex c = unflat(cur);
    const Vec3 cc = map_.center(c);
    const bool from_occupied = map_.occupied(c, now);
    for (int dk = -1; dk <= 1; ++dk)
      for (int dj = -1; dj <= 1; ++dj)
        for (int di = -1; di <= 1; ++di) {
          if (!di && !dj && !dk) continue;
          const GridIndex nb{c.i + di, c.j + dj, c.k + dk};
          if (!map_.in_bounds(nb)) continue;
          const Vec3 nc = map_.center(nb);
          // A diagonal move touches every cell between c and nb: all must be
          // passable, so the path never cuts a corner.
          bool passable = true;
          for (int sk = 0; sk <= (dk != 0) && passable; ++sk)
            for (int sj = 0; sj <= (dj != 0) && passable; ++sj)
              for (int si = 0; si <= (di != 0) && passable; ++si) {
                if (!si && !sj && !sk) continue;
                const GridIndex g{c.i + si * di, c.j + sj * dj, c.k + sk * dk};
                passable = !blocked(g, start, now, from_occupied);
              }
          if (!passable) continue;
          const size_t nf = map_.flat(nb);
          visit(nf);
          if (closed_[nf]) continue;
          const float step = float(move_time(cc, nc));
          const float g = g_[cur] + (map_.occupied(nb, now) ? kOccupiedCost * step : step);
          if (g < g_[nf]) {
            g_[nf] = g;
            parent_[nf] = cur;
            open.push({g + float(move_time(nc, tc)), int32_t(nf)});
          }
        }
  }

  if (stamp_[tf] != run_ || !closed_[tf]) return res;  // unreachable or budget hit

  std::vector<Vec3> cells;
  for (int32_t f = int32_t(tf); f != -1; f = parent_[f]) cells.push_back(map_.center(unflat(f)));
  std::reverse(cells.begin(), cells.end());
  cells.front() = start;
  cells.back() = goal;
  res.time_s = g_[tf];
  res.path = prune(cells, now);
  res.ok = true;
  return res;
}

std::vector<Vec3> TimeAStar::prune(const std::vector<Vec3> &cells, double now) const {
  // Greedy line-of-sight: from each anchor jump to the furthest visible cell.
  std::vector<Vec3> out{cells.front()};
  size_t anchor = 0;
  // From inside occupied space, keep A*'s way out: no short cut across it.
  if (!map_.is_free(cells.front(), now)) {
    size_t exit = 1;
    while (exit + 1 < cells.size() && !map_.is_free(cells[exit], now)) ++exit;
    out.push_back(cells[exit]);
    anchor = exit;
  }
  while (anchor + 1 < cells.size()) {
    size_t next = anchor + 1;
    for (size_t k = cells.size() - 1; k > anchor + 1; --k) {
      if (map_.segment_free(cells[anchor], cells[k], now)) {
        next = k;
        break;
      }
    }
    out.push_back(cells[next]);
    anchor = next;
  }
  return out;
}

// ------------------------------------------------------------- PathFollower

double PathFollower::project(const Vec3 &pos, size_t seg) const {
  const Vec3 a = path_[seg], d = path_[seg + 1] - a;
  const double len2 = d.x * d.x + d.y * d.y + d.z * d.z;
  if (len2 < 1e-9) return 1.0;
  const Vec3 r = pos - a;
  return std::clamp((r.x * d.x + r.y * d.y + r.z * d.z) / len2, 0.0, 1.0);
}

double PathFollower::corner_speed_limit(const Vec3 &pos, double a_brake, double corner_tol) const {
  // Allowed speed `dist` metres from the corner at vertex k, before or after it.
  const auto limit_at = [&](size_t k, double dist) {
    const Vec3 in = path_[k] - path_[k - 1], out = path_[k + 1] - path_[k];
    const double n = in.norm() * out.norm();
    if (n < 1e-9) return std::numeric_limits<double>::infinity();
    const double cos_turn = (in.x * out.x + in.y * out.y + in.z * out.z) / n;
    if (cos_turn > 1.0 - 1e-6) return std::numeric_limits<double>::infinity();
    return std::sqrt(2.0 * kCornerBrakeShare * a_brake * (corner_tol / (1.0 - cos_turn) + dist));
  };
  const double leg = (path_[seg_ + 1] - path_[seg_]).norm();
  const double u = project(pos, seg_);
  // The corner just passed counts too: speeding up too soon leaves the old
  // sideways motion uncancelled, because both draw on the same acceleration.
  double limit = seg_ > 0 ? limit_at(seg_, leg * u) : std::numeric_limits<double>::infinity();
  double dist = leg * (1.0 - u);
  for (size_t k = seg_ + 1; k + 1 < path_.size(); ++k) {
    limit = std::min(limit, limit_at(k, dist));
    dist += (path_[k + 1] - path_[k]).norm();
  }
  return limit;
}

void PathFollower::carrot(const Vec3 &pos, double lookahead, double v_max, double a_brake, Vec3 &goal,
                          Vec3 &goal_vel, double corner_tol) {
  // Move to the next segment once this one is (nearly) done.
  while (seg_ + 2 < path_.size() && project(pos, seg_) > 0.999) ++seg_;
  const double u = project(pos, seg_);
  Vec3 p = path_[seg_] + (path_[seg_ + 1] - path_[seg_]) * u;
  double left = lookahead;
  size_t s = seg_;
  Vec3 dir{};
  while (true) {
    const Vec3 to_end = path_[s + 1] - p;
    const double d = to_end.norm();
    if (d > 1e-6) dir = to_end * (1.0 / d);
    if (d >= left || s + 2 >= path_.size()) {
      p = p + dir * std::min(left, d);
      break;
    }
    left -= d;
    p = path_[s + 1];
    ++s;
  }
  goal = p;
  const double v = std::min({v_max, std::sqrt(2.0 * a_brake * std::max(0.0, remaining(pos))),
                             corner_speed_limit(pos, a_brake, corner_tol)});
  goal_vel = dir * v;
}

double PathFollower::remaining(const Vec3 &pos) const {
  if (empty()) return 0.0;
  const double u = project(pos, seg_);
  double d = (path_[seg_ + 1] - path_[seg_]).norm() * (1.0 - u);
  for (size_t s = seg_ + 1; s + 1 < path_.size(); ++s) d += (path_[s + 1] - path_[s]).norm();
  return d;
}

bool PathFollower::ahead_free(const Vec3 &pos, double horizon, const OccupancyMap &map, double now,
                              double escape) const {
  if (empty()) return true;
  Vec3 a = path_[seg_] + (path_[seg_ + 1] - path_[seg_]) * project(pos, seg_);
  double left = horizon;
  for (size_t s = seg_; s + 1 < path_.size() && left > 0; ++s) {
    const Vec3 to = path_[s + 1] - a;
    const double d = to.norm();
    const Vec3 b = d > left ? a + to * (left / d) : path_[s + 1];
    if (!map.segment_free(a, b, now, true, escape)) return false;
    escape = std::max(0.0, escape - d);
    left -= d;
    a = path_[s + 1];
  }
  return true;
}

}  // namespace follow_mission
