// LaCAM: lazy constraints addition search for MAPF (Okumura, AAAI 2023).
//
// High level: depth-first search over joint configurations. Each high-level
// node owns a queue of low-level constraint nodes ("agent i goes to v next"),
// expanded lazily one at a time. PIBT generates a successor configuration that
// respects the chain of constraints. Because the constraint tree eventually
// enumerates every successor configuration, the search is complete.
#include <algorithm>
#include <cstddef>
#include <deque>
#include <functional>
#include <memory>
#include <numeric>
#include <random>
#include <stdexcept>
#include <unordered_map>
#include <vector>

#include "clock.hpp"
#include "wfo/mapf.hpp"

namespace wfo {

namespace {

using Config = std::vector<int>;

struct ConfigHash {
  size_t operator()(const Config& c) const {
    size_t h = c.size();
    for (int v : c) h ^= std::hash<int>()(v) + 0x9e3779b97f4a7c15ULL + (h << 6) + (h >> 2);
    return h;
  }
};

struct LowNode {
  int depth = 0;
  int who = -1;
  int where = -1;
  std::shared_ptr<const LowNode> parent;
};

struct HighNode {
  Config q;
  HighNode* parent = nullptr;
  std::vector<double> priority;
  std::vector<int> order;
  std::deque<std::shared_ptr<const LowNode>> tree;
};

class Generator {
 public:
  Generator(const Grid& g, const std::vector<std::vector<int>>& dist, uint64_t seed)
      : g_(g),
        dist_(dist),
        rng_(seed),
        occNow_(static_cast<size_t>(g.size()), -1),
        occNext_(static_cast<size_t>(g.size()), -1) {}

  /// Fills `out` with a successor of `node.q` consistent with constraint
  /// chain `low`. Returns false if PIBT cannot satisfy the constraints.
  bool generate(const HighNode& node, const LowNode* low, Config& out) {
    const Config& q = node.q;
    const size_t n = q.size();
    q_ = &q;
    next_.assign(n, -1);
    for (size_t i = 0; i < n; ++i) occNow_[static_cast<size_t>(q[i])] = static_cast<int>(i);
    bool ok = true;
    for (const LowNode* l = low; l != nullptr && l->who >= 0 && ok; l = l->parent.get()) {
      const auto w = static_cast<size_t>(l->where);
      if (occNext_[w] != -1) ok = false;
      const int k = occNow_[w];
      if (k != -1 && k != l->who && next_[static_cast<size_t>(k)] == q[static_cast<size_t>(l->who)]) ok = false;
      if (!ok) break;
      next_[static_cast<size_t>(l->who)] = l->where;
      occNext_[w] = l->who;
    }
    if (ok) {
      for (int a : node.order)
        if (next_[static_cast<size_t>(a)] == -1) plan(a, -1);
      ok = valid();
    }
    for (size_t i = 0; i < n; ++i) {
      occNow_[static_cast<size_t>(q[i])] = -1;
      if (next_[i] != -1) occNext_[static_cast<size_t>(next_[i])] = -1;
    }
    if (ok) out = next_;
    return ok;
  }

 private:
  bool plan(int a, int b) {
    const Config& q = *q_;
    const int v = q[static_cast<size_t>(a)];
    const std::vector<int>& dist = dist_[static_cast<size_t>(a)];
    g_.neighbors(v, cand_);
    cand_.push_back(v);
    std::shuffle(cand_.begin(), cand_.end(), rng_);
    std::stable_sort(cand_.begin(), cand_.end(),
                     [&](int x, int y) { return dist[static_cast<size_t>(x)] < dist[static_cast<size_t>(y)]; });
    const std::vector<int> cand = cand_;  // recursion reuses cand_
    for (int c : cand) {
      const auto sc = static_cast<size_t>(c);
      if (occNext_[sc] != -1) continue;
      if (b != -1 && q[static_cast<size_t>(b)] == c) continue;
      const int k = occNow_[sc];
      if (k != -1 && k != a && next_[static_cast<size_t>(k)] == v) continue;  // swap with a decided agent
      occNext_[sc] = a;
      next_[static_cast<size_t>(a)] = c;
      if (k != -1 && k != a && next_[static_cast<size_t>(k)] == -1) {
        if (!plan(k, a)) {
          if (occNext_[sc] == a) occNext_[sc] = -1;
          continue;
        }
      }
      return true;
    }
    next_[static_cast<size_t>(a)] = v;
    occNext_[static_cast<size_t>(v)] = a;
    return false;
  }

  bool valid() {
    const Config& q = *q_;
    const size_t n = q.size();
    std::unordered_map<int, int> at;
    at.reserve(n * 2);
    for (size_t i = 0; i < n; ++i) {
      if (next_[i] < 0) return false;
      if (next_[i] != q[i] && !g_.adjacent(next_[i], q[i])) return false;
      if (!at.emplace(next_[i], static_cast<int>(i)).second) return false;
    }
    for (size_t i = 0; i < n; ++i) {
      if (next_[i] == q[i]) continue;
      const int k = occNow_[static_cast<size_t>(next_[i])];
      if (k != -1 && k != static_cast<int>(i) && next_[static_cast<size_t>(k)] == q[i]) return false;
    }
    return true;
  }

  const Grid& g_;
  const std::vector<std::vector<int>>& dist_;
  std::mt19937_64 rng_;
  const Config* q_ = nullptr;
  Config next_;
  std::vector<int> occNow_;
  std::vector<int> occNext_;
  std::vector<int> cand_;
};

}  // namespace

MAPFResult lacam(const Grid& g, const std::vector<int>& starts, const std::vector<int>& goals, double timeLimitSec,
                 uint64_t seed, long maxNodes) {
  const double t0 = nowSeconds();
  const double deadline = t0 + timeLimitSec;
  MAPFResult res;
  const size_t n = starts.size();
  if (goals.size() != n) throw std::invalid_argument("starts/goals size mismatch");
  {
    std::vector<uint8_t> s(static_cast<size_t>(g.size()), 0), e(static_cast<size_t>(g.size()), 0);
    for (size_t i = 0; i < n; ++i) {
      if (!g.isFree(starts[i]) || !g.isFree(goals[i])) throw std::invalid_argument("start/goal on obstacle");
      if (s[static_cast<size_t>(starts[i])]++ != 0) throw std::invalid_argument("duplicate start");
      if (e[static_cast<size_t>(goals[i])]++ != 0) throw std::invalid_argument("duplicate goal");
    }
  }
  std::vector<std::vector<int>> dist(n);
  for (size_t i = 0; i < n; ++i) {
    dist[i] = g.bfs(goals[i]);
    if (dist[i][static_cast<size_t>(starts[i])] >= kInf) {
      res.status = "infeasible";
      res.runtimeMs = (nowSeconds() - t0) * 1000.0;
      return res;
    }
  }

  std::deque<std::unique_ptr<HighNode>> storage;
  std::unordered_map<Config, HighNode*, ConfigHash> explored;
  std::vector<HighNode*> open;  // DFS stack
  std::mt19937_64 rng(seed);
  Generator gen(g, dist, seed + 1);

  auto makeNode = [&](Config q, HighNode* parent) {
    auto node = std::make_unique<HighNode>();
    node->q = std::move(q);
    node->parent = parent;
    node->priority.resize(n);
    for (size_t i = 0; i < n; ++i) {
      if (parent == nullptr) {
        node->priority[i] = static_cast<double>(dist[i][static_cast<size_t>(node->q[i])]) / static_cast<double>(n + 1);
      } else {
        const double p = parent->priority[i];
        node->priority[i] = node->q[i] != goals[i] ? p + 1.0 : p - static_cast<double>(static_cast<long long>(p));
      }
    }
    node->order.resize(n);
    std::iota(node->order.begin(), node->order.end(), 0);
    std::stable_sort(node->order.begin(), node->order.end(), [&](int a, int b) {
      return node->priority[static_cast<size_t>(a)] > node->priority[static_cast<size_t>(b)];
    });
    node->tree.push_back(std::make_shared<const LowNode>());
    HighNode* raw = node.get();
    storage.push_back(std::move(node));
    explored.emplace(raw->q, raw);
    return raw;
  };

  open.push_back(makeNode(starts, nullptr));
  HighNode* goalNode = nullptr;
  Config next;
  std::vector<int> cand;
  long iter = 0;
  while (!open.empty()) {
    if ((++iter & 255) == 0 && nowSeconds() > deadline) {
      res.status = "timeout";
      break;
    }
    if (static_cast<long>(storage.size()) > maxNodes) {
      res.status = "node_limit";
      break;
    }
    HighNode* h = open.back();
    if (h->q == goals) {
      goalNode = h;
      break;
    }
    if (h->tree.empty()) {
      open.pop_back();
      continue;
    }
    const std::shared_ptr<const LowNode> low = h->tree.front();
    h->tree.pop_front();
    ++res.lowLevelExpanded;
    if (low->depth < static_cast<int>(n)) {
      const int i = h->order[static_cast<size_t>(low->depth)];
      const int v = h->q[static_cast<size_t>(i)];
      g.neighbors(v, cand);
      cand.push_back(v);
      std::shuffle(cand.begin(), cand.end(), rng);
      for (int c : cand) {
        auto child = std::make_shared<LowNode>();
        child->depth = low->depth + 1;
        child->who = i;
        child->where = c;
        child->parent = low;
        h->tree.push_back(std::move(child));
      }
    }
    if (!gen.generate(*h, low.get(), next)) continue;
    auto it = explored.find(next);
    if (it != explored.end()) {
      // Revisit an already known configuration (keeps DFS moving, as in the
      // reference implementation); completeness comes from the low-level tree.
      open.push_back(it->second);
      continue;
    }
    ++res.highLevelExpanded;
    open.push_back(makeNode(next, h));
  }
  if (goalNode != nullptr) {
    std::vector<const Config*> chain;
    for (const HighNode* h = goalNode; h != nullptr; h = h->parent) chain.push_back(&h->q);
    std::reverse(chain.begin(), chain.end());
    res.paths.assign(n, Path{});
    for (const Config* c : chain)
      for (size_t i = 0; i < n; ++i) res.paths[i].push_back((*c)[i]);
    res.success = true;
    res.status = "solved";
  } else if (res.status.empty()) {
    res.status = "infeasible";
  }
  for (auto& p : res.paths) trimTrailingWaits(p);
  res.soc = sumOfCosts(res.paths);
  res.makespan = makespanOf(res.paths);
  res.runtimeMs = (nowSeconds() - t0) * 1000.0;
  return res;
}

}  // namespace wfo
