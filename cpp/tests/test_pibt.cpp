#include <gtest/gtest.h>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <random>
#include <stdexcept>
#include <vector>

#include "wfo/mapf.hpp"

using namespace wfo;

namespace {

// Lifelong run: whenever an agent reaches its goal it gets a new random goal.
// Returns the number of goals reached per agent; asserts every step is
// conflict-free.
std::vector<int> lifelongRun(const Grid& g, int agents, int steps, unsigned seed) {
  std::mt19937 rng(seed);
  auto cells = g.freeCells();
  std::shuffle(cells.begin(), cells.end(), rng);
  std::vector<int> pos(cells.begin(), cells.begin() + agents);
  std::uniform_int_distribution<size_t> pick(0, cells.size() - 1);
  std::vector<int> goals(static_cast<size_t>(agents));
  for (auto& gl : goals) gl = cells[pick(rng)];
  std::vector<int> reached(static_cast<size_t>(agents), 0);
  PIBT pibt(g, seed);
  for (int t = 0; t < steps; ++t) {
    const auto next = pibt.step(pos, goals, {});
    std::vector<Path> stepPaths;
    for (size_t i = 0; i < pos.size(); ++i) stepPaths.push_back({pos[i], next[i]});
    const auto c = findConflicts(g, stepPaths, true);
    EXPECT_TRUE(c.empty()) << "conflict at step " << t;
    pos = next;
    for (size_t i = 0; i < pos.size(); ++i) {
      if (pos[i] == goals[i]) {
        ++reached[i];
        goals[i] = cells[pick(rng)];
      }
    }
  }
  return reached;
}

}  // namespace

TEST(PIBT, LifelongLivenessOnRingMap) {
  // Biconnected ring around a central block: PIBT's reachability guarantee holds.
  const Grid g = Grid::fromStrings({"......", ".####.", ".####.", ".####.", "......"});
  for (unsigned seed = 0; seed < 5; ++seed) {
    const auto reached = lifelongRun(g, 6, 600, seed);
    for (size_t i = 0; i < reached.size(); ++i) EXPECT_GE(reached[i], 3) << "agent " << i << " seed " << seed;
  }
}

TEST(PIBT, LifelongLivenessOnSmallWarehouse) {
  WarehouseParams p;
  p.shelfBlocksX = 2;
  p.shelfBlocksY = 2;
  p.shelfLength = 3;
  const Warehouse wh = makeWarehouse(p);
  for (unsigned seed = 0; seed < 5; ++seed) {
    const auto reached = lifelongRun(wh.grid, 12, 800, seed);
    for (size_t i = 0; i < reached.size(); ++i) EXPECT_GE(reached[i], 3) << "agent " << i << " seed " << seed;
  }
}

TEST(PIBT, FixedAgentsStayAndAreNotEntered) {
  const Grid g = Grid::fromStrings({"....."});
  PIBT pibt(g, 0);
  // Agent 1 is stalled in the middle; agent 0 wants to pass it.
  std::vector<int> pos{0, 2};
  const std::vector<int> goals{4, 2};
  for (int t = 0; t < 5; ++t) {
    pos = pibt.step(pos, goals, {0, 1});
    EXPECT_EQ(pos[1], 2);
    EXPECT_NE(pos[0], 2);
  }
  EXPECT_EQ(pos[0], 1);
}

TEST(PIBT, DetoursAroundDynamicallyBlockedCells) {
  const Grid g = Grid::fromStrings({".....", ".....", "....."});
  PIBT pibt(g, 0);
  pibt.setBlocked({g.id(2, 0), g.id(2, 1)});
  std::vector<int> pos{g.id(0, 0)};
  const std::vector<int> goals{g.id(4, 0)};
  EXPECT_EQ(pibt.distance(pos[0], goals[0]), 8);
  for (int t = 0; t < 12 && pos[0] != goals[0]; ++t) {
    pos = pibt.step(pos, goals, {});
    EXPECT_NE(pos[0], g.id(2, 0));
    EXPECT_NE(pos[0], g.id(2, 1));
  }
  EXPECT_EQ(pos[0], goals[0]);
}

TEST(PIBT, OneShotSolveIsConflictFreeAndMostlyComplete) {
  // PIBT is not complete for one-shot MAPF: in one-cell-wide aisles two agents
  // that must swap their order can livelock. The plan must still be
  // conflict-free, and nearly all agents reach their goals.
  const Warehouse wh = makeWarehouse(WarehouseParams{});
  std::mt19937 rng(5);
  auto cells = wh.grid.freeCells();
  std::shuffle(cells.begin(), cells.end(), rng);
  std::vector<int> starts(cells.begin(), cells.begin() + 100);
  std::shuffle(cells.begin(), cells.end(), rng);
  std::vector<int> goals(cells.begin(), cells.begin() + 100);
  const MAPFResult r = pibtSolve(wh.grid, starts, goals, 3000, 1);
  EXPECT_TRUE(findConflicts(wh.grid, r.paths).empty());
  int atGoal = 0;
  for (size_t i = 0; i < goals.size(); ++i) atGoal += r.paths[i].back() == goals[i] ? 1 : 0;
  EXPECT_GE(atGoal, 90);
}

TEST(PIBT, CorridorOrderSwapLivelocks) {
  // Documents the known limitation that LaCAM fixes (see test_lacam.cpp).
  const Grid g = Grid::fromStrings({".#######.", ".........", ".#######."});
  const std::vector<int> starts{g.id(3, 1), g.id(4, 1)};
  const std::vector<int> goals{g.id(6, 1), g.id(3, 1)};
  const MAPFResult r = pibtSolve(g, starts, goals, 500, 0);
  EXPECT_TRUE(findConflicts(g, r.paths).empty());
  EXPECT_FALSE(r.success);
}

TEST(PIBT, InvalidInputLeavesPlannerUsable) {
  // A rejected step (two agents on one cell) must not leave stale occupancy
  // behind: the next valid call has to succeed.
  const Grid g = Grid::fromStrings({"....."});
  PIBT pibt(g, 0);
  EXPECT_THROW(pibt.step({0, 2, 2}, {4, 1, 3}, {}), std::invalid_argument);
  std::vector<int> pos{0, 2};
  const std::vector<int> goals{1, 4};
  for (int t = 0; t < 6; ++t) {
    const auto next = pibt.step(pos, goals, {});
    ASSERT_EQ(next.size(), 2U);
    EXPECT_TRUE(findConflicts(g, {{pos[0], next[0]}, {pos[1], next[1]}}).empty());
    pos = next;
  }
  EXPECT_EQ(pos, goals);
}
