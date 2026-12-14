#include <algorithm>
#include <numeric>
#include <random>
#include <stdexcept>
#include <vector>

#include "clock.hpp"
#include "wfo/mapf.hpp"

namespace wfo {

PIBT::PIBT(const Grid& g, uint64_t seed)
    : grid_(g),
      rng_(seed),
      dynBlocked_(static_cast<size_t>(g.size()), 0),
      occNow_(static_cast<size_t>(g.size()), -1),
      occNext_(static_cast<size_t>(g.size()), -1) {}

void PIBT::setBlocked(const std::vector<int>& cells) {
  std::fill(dynBlocked_.begin(), dynBlocked_.end(), 0);
  blockedList_.clear();
  for (int v : cells) {
    if (v < 0 || v >= grid_.size()) throw std::out_of_range("blocked cell out of range");
    if (dynBlocked_[static_cast<size_t>(v)] == 0) blockedList_.push_back(v);
    dynBlocked_[static_cast<size_t>(v)] = 1;
  }
  distCache_.clear();
}

const std::vector<int>& PIBT::distTable(int goal) {
  auto it = distCache_.find(goal);
  if (it != distCache_.end()) return it->second;
  return distCache_.emplace(goal, grid_.bfs(goal, &dynBlocked_)).first->second;
}

int PIBT::distance(int v, int goal) { return distTable(goal)[static_cast<size_t>(v)]; }

std::vector<int> PIBT::step(const std::vector<int>& pos, const std::vector<int>& goals,
                            const std::vector<uint8_t>& fixed) {
  const size_t n = pos.size();
  if (goals.size() != n) throw std::invalid_argument("pos/goals size mismatch");
  if (!fixed.empty() && fixed.size() != n) throw std::invalid_argument("fixed size mismatch");
  if (priority_.size() != n) {
    // Fresh agents: distinct fractional tie-breakers in [0, 1).
    priority_.resize(n);
    std::uniform_real_distribution<double> u(0.0, 1.0);
    for (auto& p : priority_) p = u(rng_);
  }
  for (size_t i = 0; i < n; ++i) {
    if (!grid_.isFree(pos[i])) throw std::invalid_argument("agent on obstacle");
    const double frac = priority_[i] - static_cast<double>(static_cast<long long>(priority_[i]));
    priority_[i] = (pos[i] == goals[i]) ? frac : priority_[i] + 1.0;
  }
  pos_ = &pos;
  goals_ = &goals;
  next_.assign(n, -1);
  touchedNow_.clear();
  touchedNext_.clear();
  for (size_t i = 0; i < n; ++i) {
    if (occNow_[static_cast<size_t>(pos[i])] != -1) {
      // Leave the scratch occupancy clean so that the planner stays usable.
      for (int v : touchedNow_) occNow_[static_cast<size_t>(v)] = -1;
      touchedNow_.clear();
      pos_ = nullptr;
      goals_ = nullptr;
      throw std::invalid_argument("two agents share a cell");
    }
    occNow_[static_cast<size_t>(pos[i])] = static_cast<int>(i);
    touchedNow_.push_back(pos[i]);
  }
  for (size_t i = 0; i < n; ++i) {
    if (!fixed.empty() && fixed[i] != 0) {
      next_[i] = pos[i];
      occNext_[static_cast<size_t>(pos[i])] = static_cast<int>(i);
      touchedNext_.push_back(pos[i]);
    }
  }
  std::vector<int> order(n);
  std::iota(order.begin(), order.end(), 0);
  std::sort(order.begin(), order.end(),
            [&](int a, int b) { return priority_[static_cast<size_t>(a)] > priority_[static_cast<size_t>(b)]; });
  for (int a : order)
    if (next_[static_cast<size_t>(a)] == -1) plan(a, -1);
  for (int v : touchedNow_) occNow_[static_cast<size_t>(v)] = -1;
  for (int v : touchedNext_) occNext_[static_cast<size_t>(v)] = -1;
  pos_ = nullptr;
  goals_ = nullptr;
  return next_;
}

bool PIBT::plan(int a, int b) {
  const std::vector<int>& pos = *pos_;
  const int v = pos[static_cast<size_t>(a)];
  const std::vector<int>& dist = distTable((*goals_)[static_cast<size_t>(a)]);
  std::vector<int> cand;
  grid_.neighbors(v, cand);
  cand.erase(std::remove_if(cand.begin(), cand.end(), [&](int c) { return dynBlocked_[static_cast<size_t>(c)] != 0; }),
             cand.end());
  cand.push_back(v);
  std::shuffle(cand.begin(), cand.end(), rng_);
  std::stable_sort(cand.begin(), cand.end(),
                   [&](int x, int y) { return dist[static_cast<size_t>(x)] < dist[static_cast<size_t>(y)]; });
  for (int c : cand) {
    if (occNext_[static_cast<size_t>(c)] != -1) continue;
    if (b != -1 && pos[static_cast<size_t>(b)] == c) continue;  // no swap with the parent
    occNext_[static_cast<size_t>(c)] = a;
    touchedNext_.push_back(c);
    next_[static_cast<size_t>(a)] = c;
    const int k = occNow_[static_cast<size_t>(c)];
    if (k != -1 && k != a && next_[static_cast<size_t>(k)] == -1) {
      if (!plan(k, a)) continue;  // priority inheritance failed: try the next cell
    }
    return true;
  }
  next_[static_cast<size_t>(a)] = v;
  occNext_[static_cast<size_t>(v)] = a;
  touchedNext_.push_back(v);
  return false;
}

MAPFResult pibtSolve(const Grid& g, const std::vector<int>& starts, const std::vector<int>& goals, int maxSteps,
                     uint64_t seed) {
  const double t0 = nowSeconds();
  MAPFResult res;
  const size_t n = starts.size();
  if (goals.size() != n) throw std::invalid_argument("starts/goals size mismatch");
  PIBT pibt(g, seed);
  res.paths.assign(n, Path{});
  std::vector<int> pos = starts;
  for (size_t i = 0; i < n; ++i) res.paths[i].push_back(pos[i]);
  const std::vector<uint8_t> none;
  auto allAtGoal = [&]() {
    for (size_t i = 0; i < n; ++i)
      if (pos[i] != goals[i]) return false;
    return true;
  };
  int steps = 0;
  while (!allAtGoal() && steps < maxSteps) {
    pos = pibt.step(pos, goals, none);
    for (size_t i = 0; i < n; ++i) res.paths[i].push_back(pos[i]);
    ++steps;
    ++res.highLevelExpanded;
  }
  res.success = allAtGoal();
  res.status = res.success ? "solved" : "step_limit";
  for (auto& p : res.paths) trimTrailingWaits(p);
  res.soc = sumOfCosts(res.paths);
  res.makespan = makespanOf(res.paths);
  res.runtimeMs = (nowSeconds() - t0) * 1000.0;
  return res;
}

}  // namespace wfo
