// Multi-agent path finding: conflict checking, space-time A*, CBS,
// prioritized planning and PIBT.
#pragma once

#include <cstdint>
#include <random>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "wfo/grid.hpp"

namespace wfo {

// ---------------------------------------------------------------- conflicts

enum class ConflictType : int { Vertex = 0, Edge = 1, InvalidMove = 2, Obstacle = 3 };

/// A conflict between two agents (or a validity error of a single agent,
/// in which case a2 == -1). For an edge (swap) conflict a1 moves v1->v2 and
/// a2 moves v2->v1, arriving at time t.
struct Conflict {
  ConflictType type;
  int a1;
  int a2;
  int t;
  int v1;
  int v2;
};

/// Position of an agent at time t; agents wait at their last cell forever.
inline int positionAt(const Path& p, int t) {
  if (p.empty()) return -1;
  return t < static_cast<int>(p.size()) ? p[static_cast<size_t>(t)] : p.back();
}

/// Checks a joint plan for vertex conflicts, edge (swap) conflicts, moves
/// between non-adjacent cells and cells that are obstacles. "Following"
/// (entering a cell vacated in the same step) and rotations are allowed.
std::vector<Conflict> findConflicts(const Grid& g, const std::vector<Path>& paths, bool stopAtFirst = false);
std::vector<Conflict> findConflicts(const Grid& g, const std::vector<const Path*>& paths, bool stopAtFirst = false);

/// Sum of individual costs: an agent's cost is the time it last arrives at
/// its final cell (trailing waits at the goal are free).
long sumOfCosts(const std::vector<Path>& paths);
int makespanOf(const std::vector<Path>& paths);
void trimTrailingWaits(Path& p);

// --------------------------------------------------------- space-time A*

/// Constraints for one agent's low-level search.
class ConstraintTable {
 public:
  explicit ConstraintTable(int numCells);
  void addVertex(int v, int t);
  void addEdge(int from, int to, int t);  // forbid moving from->to arriving at t
  void addPermanent(int v, int fromT);    // v unusable for all times >= fromT
  bool vertexBlocked(int v, int t) const;
  bool edgeBlocked(int from, int to, int t) const;
  int lastVertexTime(int v) const { return lastVertexT_[static_cast<size_t>(v)]; }
  int permanentFrom(int v) const { return permanentFrom_[static_cast<size_t>(v)]; }
  int maxTime() const { return maxT_; }

 private:
  long long key(int v, int t) const { return static_cast<long long>(t) * cells_ + v; }
  int cells_;
  int maxT_ = 0;
  std::unordered_set<long long> vertex_;
  std::unordered_set<long long> edge_;
  std::vector<int> lastVertexT_;
  std::vector<int> permanentFrom_;
};

/// Conflict-avoidance table used for tie-breaking (fewer collisions with
/// other agents' current paths).
class ConflictAvoidanceTable {
 public:
  explicit ConflictAvoidanceTable(int numCells);
  void addPath(const Path& p);
  int count(int v, int t) const;
  int horizon() const { return horizon_; }

 private:
  int cells_;
  int horizon_ = 0;
  std::unordered_map<long long, int> occ_;
  std::vector<int> finalFrom_;
};

struct AStarStats {
  long expanded = 0;
  long generated = 0;
};

/// Space-time A* from start to goal. The returned path ends at the goal at a
/// time from which the agent can stay there forever. Empty path = no
/// solution (or deadline / horizon reached).
Path spaceTimeAStar(const Grid& g, int start, int goal, const ConstraintTable& ct, const std::vector<int>& h,
                    const ConflictAvoidanceTable* cat, double deadlineSec, AStarStats* stats);

// ------------------------------------------------------------ batch MAPF

struct MAPFResult {
  bool success = false;
  std::string status;  // solved | timeout | node_limit | infeasible | step_limit
  std::vector<Path> paths;
  long soc = 0;
  int makespan = 0;
  double runtimeMs = 0.0;
  long highLevelExpanded = 0;
  long lowLevelExpanded = 0;
};

/// Conflict-Based Search (Sharon et al. 2015), optimal for sum-of-costs.
/// Best-first on (cost, #conflicts); space-time A* low level with conflict
/// avoidance tie-breaking.
MAPFResult cbs(const Grid& g, const std::vector<int>& starts, const std::vector<int>& goals, double timeLimitSec,
               long maxNodes = 2000000);

/// Prioritized planning: agents plan one after another, treating earlier
/// agents' paths as moving obstacles. Random restarts of the order until the
/// time limit. Incomplete and suboptimal, but scales.
MAPFResult prioritized(const Grid& g, const std::vector<int>& starts, const std::vector<int>& goals,
                       double timeLimitSec, uint64_t seed = 0);

// ------------------------------------------------------------------- PIBT

/// Priority Inheritance with Backtracking (Okumura et al. 2019/2022) for one
/// timestep at a time. Suitable for lifelong MAPF: goals can change between
/// calls.
class PIBT {
 public:
  PIBT(const Grid& g, uint64_t seed);

  /// Computes next positions for all agents. `fixed[i] != 0` forces agent i
  /// to stay (stalled robot). The result is conflict-free w.r.t. `pos`.
  std::vector<int> step(const std::vector<int>& pos, const std::vector<int>& goals, const std::vector<uint8_t>& fixed);

  /// Dynamic obstacles known to the planner (e.g. a blocked cell reported by
  /// the execution monitor). Clears the distance cache.
  void setBlocked(const std::vector<int>& cells);
  const std::vector<int>& blockedCells() const { return blockedList_; }

  /// Distance from v to goal under the current dynamic obstacles.
  int distance(int v, int goal);
  const std::vector<double>& priorities() const { return priority_; }
  void resetPriorities() { priority_.clear(); }

 private:
  bool plan(int a, int b);
  const std::vector<int>& distTable(int goal);

  Grid grid_;
  std::mt19937_64 rng_;
  std::vector<uint8_t> dynBlocked_;
  std::vector<int> blockedList_;
  std::unordered_map<int, std::vector<int>> distCache_;
  std::vector<double> priority_;
  // per-step scratch
  const std::vector<int>* pos_ = nullptr;
  const std::vector<int>* goals_ = nullptr;
  std::vector<int> next_;
  std::vector<int> occNow_;
  std::vector<int> occNext_;
  std::vector<int> touchedNow_;
  std::vector<int> touchedNext_;
};

/// One-shot MAPF solved by running PIBT until all agents are at their goals
/// simultaneously (or `maxSteps`). PIBT alone is not complete for one-shot
/// MAPF: two agents that must swap order inside a one-cell-wide corridor can
/// livelock. See `lacam` for a complete alternative.
MAPFResult pibtSolve(const Grid& g, const std::vector<int>& starts, const std::vector<int>& goals, int maxSteps,
                     uint64_t seed = 0);

// ------------------------------------------------------------------ LaCAM

/// LaCAM (Okumura 2023): depth-first search over joint configurations where
/// PIBT generates successors under lazily enumerated low-level constraints.
/// Complete for one-shot MAPF (returns "infeasible" after exhausting the
/// reachable configurations), suboptimal. `maxNodes` bounds memory.
MAPFResult lacam(const Grid& g, const std::vector<int>& starts, const std::vector<int>& goals, double timeLimitSec,
                 uint64_t seed = 0, long maxNodes = 2000000);

}  // namespace wfo
