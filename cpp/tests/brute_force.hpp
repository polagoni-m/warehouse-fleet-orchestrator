// Test helpers: exhaustive joint-state search and random instances.
#pragma once

#include <algorithm>
#include <functional>
#include <map>
#include <queue>
#include <random>
#include <utility>
#include <vector>

#include "wfo/mapf.hpp"

namespace wfo_test {

using wfo::Grid;

// Exhaustive joint-state Dijkstra for sum-of-costs MAPF. An agent may
// "declare done" (for free) when on its goal; afterwards it stays forever.
// Every step costs the number of agents not yet done. Returns -1 if
// infeasible.
inline long bruteForceSoc(const Grid& g, const std::vector<int>& starts, const std::vector<int>& goals) {
  const int k = static_cast<int>(starts.size());
  const long long S = g.size();
  auto encode = [&](const std::vector<int>& pos, int mask) {
    long long key = mask;
    for (int p : pos) key = key * S + p;
    return key;
  };
  using Entry = std::pair<long, std::pair<std::vector<int>, int>>;
  auto cmp = [](const Entry& a, const Entry& b) { return a.first > b.first; };
  std::priority_queue<Entry, std::vector<Entry>, decltype(cmp)> pq(cmp);
  std::map<long long, long> best;
  pq.push({0, {starts, 0}});
  best[encode(starts, 0)] = 0;
  const int full = (1 << k) - 1;
  while (!pq.empty()) {
    auto [d, st] = pq.top();
    pq.pop();
    const auto& [pos, mask] = st;
    if (best[encode(pos, mask)] < d) continue;
    if (mask == full) return d;
    auto relax = [&](const std::vector<int>& np, int nm, long nd) {
      const long long key = encode(np, nm);
      auto it = best.find(key);
      if (it == best.end() || nd < it->second) {
        best[key] = nd;
        pq.push({nd, {np, nm}});
      }
    };
    for (int i = 0; i < k; ++i)
      if (!(mask & (1 << i)) && pos[static_cast<size_t>(i)] == goals[static_cast<size_t>(i)])
        relax(pos, mask | (1 << i), d);
    const int active = k - __builtin_popcount(static_cast<unsigned>(mask));
    std::vector<int> np(pos);
    std::function<void(int)> rec = [&](int i) {
      if (i == k) {
        for (int a = 0; a < k; ++a)
          for (int b = a + 1; b < k; ++b) {
            if (np[static_cast<size_t>(a)] == np[static_cast<size_t>(b)]) return;
            if (np[static_cast<size_t>(a)] == pos[static_cast<size_t>(b)] &&
                np[static_cast<size_t>(b)] == pos[static_cast<size_t>(a)] &&
                pos[static_cast<size_t>(a)] != pos[static_cast<size_t>(b)])
              return;
          }
        relax(np, mask, d + active);
        return;
      }
      std::vector<int> opts{pos[static_cast<size_t>(i)]};
      if (!(mask & (1 << i))) {
        auto nb = g.neighbors(pos[static_cast<size_t>(i)]);
        opts.insert(opts.end(), nb.begin(), nb.end());
      }
      for (int o : opts) {
        np[static_cast<size_t>(i)] = o;
        rec(i + 1);
      }
      np[static_cast<size_t>(i)] = pos[static_cast<size_t>(i)];
    };
    rec(0);
  }
  return -1;
}

struct Instance {
  Grid g;
  std::vector<int> starts, goals;
};

inline Instance randomInstance(std::mt19937& rng, int w, int h, int agents, double obstacleRatio) {
  std::uniform_real_distribution<double> u(0.0, 1.0);
  Grid g(w, h);
  for (auto& b : g.blocked) b = u(rng) < obstacleRatio ? 1 : 0;
  auto cells = g.freeCells();
  std::shuffle(cells.begin(), cells.end(), rng);
  Instance in{g, {}, {}};
  if (static_cast<int>(cells.size()) < agents) return in;
  in.starts.assign(cells.begin(), cells.begin() + agents);
  std::shuffle(cells.begin(), cells.end(), rng);
  in.goals.assign(cells.begin(), cells.begin() + agents);
  return in;
}

}  // namespace wfo_test
