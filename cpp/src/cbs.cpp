#include <algorithm>
#include <deque>
#include <memory>
#include <queue>
#include <random>
#include <stdexcept>
#include <vector>

#include "clock.hpp"
#include "wfo/mapf.hpp"

namespace wfo {

namespace {

struct CbsConstraint {
  int agent;
  int t;
  int from;  // -1 for a vertex constraint
  int to;    // the constrained vertex (or the edge target)
};

struct CbsNode {
  int parent = -1;
  bool hasConstraint = false;
  CbsConstraint c{};
  std::vector<std::shared_ptr<const Path>> paths;
  long cost = 0;
  int numConflicts = 0;
};

struct OpenEntry {
  long cost;
  int conflicts;
  int idx;
};
struct OpenCompare {
  bool operator()(const OpenEntry& a, const OpenEntry& b) const {
    if (a.cost != b.cost) return a.cost > b.cost;
    if (a.conflicts != b.conflicts) return a.conflicts > b.conflicts;
    return a.idx < b.idx;  // depth-first among ties
  }
};

long pathCost(const Path& p) { return p.empty() ? 0 : static_cast<long>(p.size()) - 1; }

std::vector<const Path*> rawPaths(const CbsNode& n) {
  std::vector<const Path*> out;
  out.reserve(n.paths.size());
  for (const auto& p : n.paths) out.push_back(p.get());
  return out;
}

void validateInstance(const Grid& g, const std::vector<int>& starts, const std::vector<int>& goals) {
  if (starts.size() != goals.size()) throw std::invalid_argument("starts/goals size mismatch");
  std::vector<uint8_t> s(static_cast<size_t>(g.size()), 0), e(static_cast<size_t>(g.size()), 0);
  for (size_t i = 0; i < starts.size(); ++i) {
    if (!g.isFree(starts[i]) || !g.isFree(goals[i])) throw std::invalid_argument("start/goal on obstacle");
    if (s[static_cast<size_t>(starts[i])]++ != 0) throw std::invalid_argument("duplicate start");
    if (e[static_cast<size_t>(goals[i])]++ != 0) throw std::invalid_argument("duplicate goal");
  }
}

void finalize(MAPFResult& r, double t0) {
  for (auto& p : r.paths) trimTrailingWaits(p);
  r.soc = sumOfCosts(r.paths);
  r.makespan = makespanOf(r.paths);
  r.runtimeMs = (nowSeconds() - t0) * 1000.0;
}

}  // namespace

MAPFResult cbs(const Grid& g, const std::vector<int>& starts, const std::vector<int>& goals, double timeLimitSec,
               long maxNodes) {
  const double t0 = nowSeconds();
  const double deadline = t0 + timeLimitSec;
  validateInstance(g, starts, goals);
  MAPFResult res;
  const size_t n = starts.size();
  std::vector<std::vector<int>> h(n);
  for (size_t i = 0; i < n; ++i) {
    h[i] = g.bfs(goals[i]);
    if (h[i][static_cast<size_t>(starts[i])] >= kInf) {
      res.status = "infeasible";
      finalize(res, t0);
      return res;
    }
  }

  std::deque<CbsNode> nodes;
  auto lowLevel = [&](int nodeIdx, int agent, const std::vector<std::shared_ptr<const Path>>& paths) -> Path {
    ConstraintTable ct(g.size());
    for (int i = nodeIdx; i >= 0; i = nodes[static_cast<size_t>(i)].parent) {
      const CbsNode& nd = nodes[static_cast<size_t>(i)];
      if (!nd.hasConstraint || nd.c.agent != agent) continue;
      if (nd.c.from < 0)
        ct.addVertex(nd.c.to, nd.c.t);
      else
        ct.addEdge(nd.c.from, nd.c.to, nd.c.t);
    }
    ConflictAvoidanceTable cat(g.size());
    for (size_t j = 0; j < paths.size(); ++j)
      if (static_cast<int>(j) != agent && paths[j]) cat.addPath(*paths[j]);
    AStarStats st;
    Path p = spaceTimeAStar(g, starts[static_cast<size_t>(agent)], goals[static_cast<size_t>(agent)], ct,
                            h[static_cast<size_t>(agent)], &cat, deadline, &st);
    res.lowLevelExpanded += st.expanded;
    return p;
  };

  // Root node.
  nodes.emplace_back();
  nodes[0].paths.resize(n);
  for (size_t i = 0; i < n; ++i) {
    Path p = lowLevel(0, static_cast<int>(i), nodes[0].paths);
    if (p.empty()) {
      res.status = nowSeconds() > deadline ? "timeout" : "infeasible";
      finalize(res, t0);
      return res;
    }
    nodes[0].cost += pathCost(p);
    nodes[0].paths[i] = std::make_shared<const Path>(std::move(p));
  }
  nodes[0].numConflicts = static_cast<int>(findConflicts(g, rawPaths(nodes[0])).size());

  std::priority_queue<OpenEntry, std::vector<OpenEntry>, OpenCompare> open;
  open.push({nodes[0].cost, nodes[0].numConflicts, 0});
  while (!open.empty()) {
    if (nowSeconds() > deadline) {
      res.status = "timeout";
      break;
    }
    if (static_cast<long>(nodes.size()) > maxNodes) {
      res.status = "node_limit";
      break;
    }
    const int idx = open.top().idx;
    open.pop();
    ++res.highLevelExpanded;
    const auto first = findConflicts(g, rawPaths(nodes[static_cast<size_t>(idx)]), true);
    if (first.empty()) {
      res.success = true;
      res.status = "solved";
      for (const auto& p : nodes[static_cast<size_t>(idx)].paths) res.paths.push_back(*p);
      break;
    }
    const Conflict& c = first.front();
    for (int side = 0; side < 2; ++side) {
      CbsConstraint con{};
      if (c.type == ConflictType::Vertex) {
        con = {side == 0 ? c.a1 : c.a2, c.t, -1, c.v1};
      } else if (c.type == ConflictType::Edge) {
        con = side == 0 ? CbsConstraint{c.a1, c.t, c.v1, c.v2} : CbsConstraint{c.a2, c.t, c.v2, c.v1};
      } else {
        throw std::logic_error("low level produced an invalid path");
      }
      CbsNode child;
      child.parent = idx;
      child.hasConstraint = true;
      child.c = con;
      child.paths = nodes[static_cast<size_t>(idx)].paths;
      nodes.push_back(std::move(child));
      const int cidx = static_cast<int>(nodes.size()) - 1;
      Path p = lowLevel(cidx, con.agent, nodes[static_cast<size_t>(cidx)].paths);
      if (p.empty()) {
        nodes.pop_back();
        continue;
      }
      CbsNode& cn = nodes[static_cast<size_t>(cidx)];
      cn.cost =
          nodes[static_cast<size_t>(idx)].cost - pathCost(*cn.paths[static_cast<size_t>(con.agent)]) + pathCost(p);
      cn.paths[static_cast<size_t>(con.agent)] = std::make_shared<const Path>(std::move(p));
      cn.numConflicts = static_cast<int>(findConflicts(g, rawPaths(cn)).size());
      open.push({cn.cost, cn.numConflicts, cidx});
    }
  }
  if (res.status.empty()) res.status = "infeasible";
  finalize(res, t0);
  return res;
}

MAPFResult prioritized(const Grid& g, const std::vector<int>& starts, const std::vector<int>& goals,
                       double timeLimitSec, uint64_t seed) {
  const double t0 = nowSeconds();
  const double deadline = t0 + timeLimitSec;
  validateInstance(g, starts, goals);
  MAPFResult res;
  const size_t n = starts.size();
  std::vector<std::vector<int>> h(n);
  for (size_t i = 0; i < n; ++i) {
    h[i] = g.bfs(goals[i]);
    if (h[i][static_cast<size_t>(starts[i])] >= kInf) {
      res.status = "infeasible";
      finalize(res, t0);
      return res;
    }
  }
  // First order: longest distance first (a common heuristic); then random restarts.
  std::vector<int> order(n);
  for (size_t i = 0; i < n; ++i) order[i] = static_cast<int>(i);
  std::sort(order.begin(), order.end(), [&](int a, int b) {
    return h[static_cast<size_t>(a)][static_cast<size_t>(starts[static_cast<size_t>(a)])] >
           h[static_cast<size_t>(b)][static_cast<size_t>(starts[static_cast<size_t>(b)])];
  });
  std::mt19937_64 rng(seed);
  while (nowSeconds() < deadline) {
    ++res.highLevelExpanded;  // number of orderings tried
    ConstraintTable ct(g.size());
    std::vector<Path> paths(n);
    bool ok = true;
    for (int a : order) {
      AStarStats st;
      Path p = spaceTimeAStar(g, starts[static_cast<size_t>(a)], goals[static_cast<size_t>(a)], ct,
                              h[static_cast<size_t>(a)], nullptr, deadline, &st);
      res.lowLevelExpanded += st.expanded;
      if (p.empty()) {
        ok = false;
        break;
      }
      for (size_t t = 0; t < p.size(); ++t) {
        ct.addVertex(p[t], static_cast<int>(t));
        if (t > 0 && p[t] != p[t - 1]) ct.addEdge(p[t], p[t - 1], static_cast<int>(t));
      }
      ct.addPermanent(p.back(), static_cast<int>(p.size()) - 1);
      paths[static_cast<size_t>(a)] = std::move(p);
    }
    if (ok) {
      res.success = true;
      res.status = "solved";
      res.paths = std::move(paths);
      break;
    }
    std::shuffle(order.begin(), order.end(), rng);
  }
  if (res.status.empty()) res.status = "timeout";
  finalize(res, t0);
  return res;
}

}  // namespace wfo
