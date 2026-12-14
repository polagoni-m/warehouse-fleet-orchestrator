#include <algorithm>
#include <queue>
#include <unordered_set>
#include <vector>

#include "clock.hpp"
#include "wfo/mapf.hpp"

namespace wfo {

ConstraintTable::ConstraintTable(int numCells)
    : cells_(numCells),
      lastVertexT_(static_cast<size_t>(numCells), -1),
      permanentFrom_(static_cast<size_t>(numCells), kInf) {}

void ConstraintTable::addVertex(int v, int t) {
  vertex_.insert(key(v, t));
  lastVertexT_[static_cast<size_t>(v)] = std::max(lastVertexT_[static_cast<size_t>(v)], t);
  maxT_ = std::max(maxT_, t);
}

void ConstraintTable::addEdge(int from, int to, int t) {
  edge_.insert(key(from, t) * cells_ + to);
  maxT_ = std::max(maxT_, t);
}

void ConstraintTable::addPermanent(int v, int fromT) {
  permanentFrom_[static_cast<size_t>(v)] = std::min(permanentFrom_[static_cast<size_t>(v)], fromT);
  maxT_ = std::max(maxT_, fromT);
}

bool ConstraintTable::vertexBlocked(int v, int t) const {
  if (t >= permanentFrom_[static_cast<size_t>(v)]) return true;
  return !vertex_.empty() && vertex_.count(key(v, t)) > 0;
}

bool ConstraintTable::edgeBlocked(int from, int to, int t) const {
  return !edge_.empty() && edge_.count(key(from, t) * cells_ + to) > 0;
}

ConflictAvoidanceTable::ConflictAvoidanceTable(int numCells)
    : cells_(numCells), finalFrom_(static_cast<size_t>(numCells), kInf) {}

void ConflictAvoidanceTable::addPath(const Path& p) {
  if (p.empty()) return;
  for (size_t t = 0; t + 1 < p.size(); ++t) ++occ_[static_cast<long long>(t) * cells_ + p[t]];
  const int tEnd = static_cast<int>(p.size()) - 1;
  finalFrom_[static_cast<size_t>(p.back())] = std::min(finalFrom_[static_cast<size_t>(p.back())], tEnd);
  horizon_ = std::max(horizon_, tEnd);
}

int ConflictAvoidanceTable::count(int v, int t) const {
  int c = 0;
  auto it = occ_.find(static_cast<long long>(t) * cells_ + v);
  if (it != occ_.end()) c += it->second;
  if (t >= finalFrom_[static_cast<size_t>(v)]) c += 1;
  return c;
}

namespace {
struct Node {
  int v;
  int t;
  int conf;
  int parent;
};
struct QEntry {
  int f;
  int conf;
  int g;
  int idx;
};
struct QCompare {
  bool operator()(const QEntry& a, const QEntry& b) const {
    if (a.f != b.f) return a.f > b.f;
    if (a.conf != b.conf) return a.conf > b.conf;
    return a.g < b.g;  // prefer deeper nodes
  }
};
}  // namespace

Path spaceTimeAStar(const Grid& g, int start, int goal, const ConstraintTable& ct, const std::vector<int>& h,
                    const ConflictAvoidanceTable* cat, double deadlineSec, AStarStats* stats) {
  if (!g.isFree(start) || !g.isFree(goal)) return {};
  if (h[static_cast<size_t>(start)] >= kInf) return {};
  if (ct.permanentFrom(goal) < kInf) return {};
  if (ct.vertexBlocked(start, 0)) return {};
  const int holdT = ct.lastVertexTime(goal) + 1;  // earliest time the agent may rest at goal
  const int capT = std::max(ct.maxTime(), cat != nullptr ? cat->horizon() : 0) + 1;
  const long long cells = g.size();

  std::vector<Node> nodes;
  nodes.reserve(1024);
  std::priority_queue<QEntry, std::vector<QEntry>, QCompare> open;
  std::unordered_set<long long> closed;
  nodes.push_back({start, 0, 0, -1});
  open.push({h[static_cast<size_t>(start)], 0, 0, 0});
  std::vector<int> nb;
  long iter = 0;
  while (!open.empty()) {
    if ((++iter & 1023) == 0 && nowSeconds() > deadlineSec) return {};
    const QEntry e = open.top();
    open.pop();
    const Node cur = nodes[static_cast<size_t>(e.idx)];
    const long long k = static_cast<long long>(std::min(cur.t, capT)) * cells + cur.v;
    if (!closed.insert(k).second) continue;
    if (stats != nullptr) ++stats->expanded;
    if (cur.v == goal && cur.t >= holdT) {
      Path p(static_cast<size_t>(cur.t) + 1);
      for (int i = e.idx; i >= 0; i = nodes[static_cast<size_t>(i)].parent)
        p[static_cast<size_t>(nodes[static_cast<size_t>(i)].t)] = nodes[static_cast<size_t>(i)].v;
      return p;
    }
    g.neighbors(cur.v, nb);
    nb.push_back(cur.v);  // wait action
    const int nt = cur.t + 1;
    for (int u : nb) {
      if (h[static_cast<size_t>(u)] >= kInf) continue;
      if (ct.vertexBlocked(u, nt)) continue;
      if (u != cur.v && ct.edgeBlocked(cur.v, u, nt)) continue;
      const long long nk = static_cast<long long>(std::min(nt, capT)) * cells + u;
      if (closed.count(nk) > 0) continue;
      const int conf = cur.conf + (cat != nullptr ? cat->count(u, nt) : 0);
      nodes.push_back({u, nt, conf, e.idx});
      open.push({nt + h[static_cast<size_t>(u)], conf, nt, static_cast<int>(nodes.size()) - 1});
      if (stats != nullptr) ++stats->generated;
    }
  }
  return {};
}

}  // namespace wfo
