#include <algorithm>
#include <cstddef>
#include <vector>

#include "wfo/mapf.hpp"

namespace wfo {

std::vector<Conflict> findConflicts(const Grid& g, const std::vector<const Path*>& paths, bool stopAtFirst) {
  std::vector<Conflict> out;
  const int n = static_cast<int>(paths.size());
  int horizon = 0;
  // Validity of each individual path.
  for (int a = 0; a < n; ++a) {
    const Path& p = *paths[static_cast<size_t>(a)];
    if (p.empty()) {
      out.push_back({ConflictType::InvalidMove, a, -1, 0, -1, -1});
      if (stopAtFirst) return out;
      continue;
    }
    horizon = std::max(horizon, static_cast<int>(p.size()));
    for (size_t t = 0; t < p.size(); ++t) {
      if (!g.isFree(p[t])) {
        out.push_back({ConflictType::Obstacle, a, -1, static_cast<int>(t), p[t], -1});
        if (stopAtFirst) return out;
      } else if (t > 0 && p[t] != p[t - 1] && !g.adjacent(p[t], p[t - 1])) {
        out.push_back({ConflictType::InvalidMove, a, -1, static_cast<int>(t), p[t - 1], p[t]});
        if (stopAtFirst) return out;
      }
    }
  }
  // Occupancy maps for time t-1 and t (stamped, to avoid clearing).
  const size_t cells = static_cast<size_t>(g.size());
  std::vector<int> prevAgent(cells, -1), prevStamp(cells, -1), curAgent(cells, -1), curStamp(cells, -1);
  for (int t = 0; t < horizon; ++t) {
    for (int a = 0; a < n; ++a) {
      const Path& p = *paths[static_cast<size_t>(a)];
      if (p.empty()) continue;
      const int v = positionAt(p, t);
      if (v < 0 || v >= g.size()) continue;
      const size_t sv = static_cast<size_t>(v);
      if (curStamp[sv] == t) {
        out.push_back({ConflictType::Vertex, curAgent[sv], a, t, v, -1});
        if (stopAtFirst) return out;
      } else {
        curStamp[sv] = t;
        curAgent[sv] = a;
      }
    }
    if (t > 0) {
      for (int a = 0; a < n; ++a) {
        const Path& p = *paths[static_cast<size_t>(a)];
        if (p.empty()) continue;
        const int u = positionAt(p, t - 1);
        const int v = positionAt(p, t);
        if (u == v || v < 0 || v >= g.size()) continue;
        const size_t sv = static_cast<size_t>(v);
        if (prevStamp[sv] != t - 1) continue;
        const int b = prevAgent[sv];
        if (b == a || b < 0) continue;
        if (positionAt(*paths[static_cast<size_t>(b)], t) == u && a < b) {
          out.push_back({ConflictType::Edge, a, b, t, u, v});
          if (stopAtFirst) return out;
        }
      }
    }
    std::swap(prevAgent, curAgent);
    std::swap(prevStamp, curStamp);
  }
  return out;
}

std::vector<Conflict> findConflicts(const Grid& g, const std::vector<Path>& paths, bool stopAtFirst) {
  std::vector<const Path*> ptrs;
  ptrs.reserve(paths.size());
  for (const auto& p : paths) ptrs.push_back(&p);
  return findConflicts(g, ptrs, stopAtFirst);
}

void trimTrailingWaits(Path& p) {
  while (p.size() > 1 && p[p.size() - 1] == p[p.size() - 2]) p.pop_back();
}

long sumOfCosts(const std::vector<Path>& paths) {
  long soc = 0;
  for (const auto& p : paths) {
    if (p.empty()) continue;
    size_t last = p.size() - 1;
    while (last > 0 && p[last - 1] == p.back()) --last;
    soc += static_cast<long>(last);
  }
  return soc;
}

int makespanOf(const std::vector<Path>& paths) {
  int m = 0;
  for (const auto& p : paths) {
    if (p.empty()) continue;
    size_t last = p.size() - 1;
    while (last > 0 && p[last - 1] == p.back()) --last;
    m = std::max(m, static_cast<int>(last));
  }
  return m;
}

}  // namespace wfo
