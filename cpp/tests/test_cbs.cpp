#include <gtest/gtest.h>

#include <algorithm>
#include <random>
#include <vector>

#include "brute_force.hpp"
#include "wfo/mapf.hpp"

using namespace wfo;

using wfo_test::bruteForceSoc;
using wfo_test::Instance;
using wfo_test::randomInstance;

TEST(AStar, MatchesBfsWithoutConstraints) {
  const Grid g = Grid::fromStrings({".....", ".###.", ".....", "#.#.#", "....."});
  const int s = g.id(0, 0);
  const int t = g.id(4, 4);
  const auto h = g.bfs(t);
  ConstraintTable ct(g.size());
  const Path p = spaceTimeAStar(g, s, t, ct, h, nullptr, 1e18, nullptr);
  ASSERT_FALSE(p.empty());
  EXPECT_EQ(static_cast<int>(p.size()) - 1, h[static_cast<size_t>(s)]);
  EXPECT_TRUE(findConflicts(g, {p}).empty());
}

TEST(AStar, RespectsVertexAndGoalConstraints) {
  const Grid g = Grid::fromStrings({"...."});
  const auto h = g.bfs(3);
  ConstraintTable ct(g.size());
  ct.addVertex(3, 5);  // goal is occupied at t=5, so the agent must arrive after
  const Path p = spaceTimeAStar(g, 0, 3, ct, h, nullptr, 1e18, nullptr);
  ASSERT_FALSE(p.empty());
  EXPECT_EQ(p.back(), 3);
  EXPECT_GE(static_cast<int>(p.size()) - 1, 6);
  for (size_t t = 0; t < p.size(); ++t) EXPECT_FALSE(t == 5 && p[t] == 3);
}

TEST(CBS, CorridorSwapUsesSidePocket) {
  // Two agents swap ends of a corridor with one side pocket.
  const Grid g = Grid::fromStrings({".....", "##.##"});
  const std::vector<int> starts{g.id(0, 0), g.id(4, 0)};
  const std::vector<int> goals{g.id(4, 0), g.id(0, 0)};
  const MAPFResult r = cbs(g, starts, goals, 5.0);
  ASSERT_TRUE(r.success) << r.status;
  EXPECT_TRUE(findConflicts(g, r.paths).empty());
  EXPECT_EQ(r.soc, bruteForceSoc(g, starts, goals));
}

TEST(CBS, ReportsInfeasibleOrTimeoutOnImpossibleSwap) {
  const Grid g = Grid::fromStrings({"..."});
  const MAPFResult r = cbs(g, {0, 2}, {2, 0}, 0.2);
  EXPECT_FALSE(r.success);
  EXPECT_TRUE(r.status == "timeout" || r.status == "infeasible") << r.status;
}

TEST(CBS, OptimalAgainstBruteForceOnRandomSmallInstances) {
  std::mt19937 rng(7);
  int compared = 0;
  for (int trial = 0; trial < 120 && compared < 60; ++trial) {
    const int agents = 2 + trial % 2;
    Instance in = randomInstance(rng, 4 + trial % 2, 4, agents, 0.2);
    if (in.starts.empty()) continue;
    const long bf = bruteForceSoc(in.g, in.starts, in.goals);
    const MAPFResult r = cbs(in.g, in.starts, in.goals, 2.0);
    if (bf < 0) {
      EXPECT_FALSE(r.success) << "trial " << trial;
      continue;
    }
    ASSERT_TRUE(r.success) << "trial " << trial << " status " << r.status;
    EXPECT_TRUE(findConflicts(in.g, r.paths).empty()) << "trial " << trial;
    EXPECT_EQ(r.soc, bf) << "trial " << trial;
    ++compared;
  }
  EXPECT_GE(compared, 40);
}

TEST(Prioritized, ProducesConflictFreePlansOnWarehouse) {
  const Warehouse wh = makeWarehouse(WarehouseParams{});
  std::mt19937 rng(3);
  auto cells = wh.grid.freeCells();
  std::shuffle(cells.begin(), cells.end(), rng);
  std::vector<int> starts(cells.begin(), cells.begin() + 40);
  std::shuffle(cells.begin(), cells.end(), rng);
  std::vector<int> goals(cells.begin(), cells.begin() + 40);
  const MAPFResult r = prioritized(wh.grid, starts, goals, 10.0, 1);
  ASSERT_TRUE(r.success) << r.status;
  EXPECT_TRUE(findConflicts(wh.grid, r.paths).empty());
  for (size_t i = 0; i < starts.size(); ++i) {
    EXPECT_EQ(r.paths[i].front(), starts[i]);
    EXPECT_EQ(r.paths[i].back(), goals[i]);
  }
}

TEST(CBS, SolvesModerateWarehouseInstance) {
  const Warehouse wh = makeWarehouse(WarehouseParams{});
  std::mt19937 rng(11);
  auto cells = wh.grid.freeCells();
  std::shuffle(cells.begin(), cells.end(), rng);
  std::vector<int> starts(cells.begin(), cells.begin() + 10);
  std::shuffle(cells.begin(), cells.end(), rng);
  std::vector<int> goals(cells.begin(), cells.begin() + 10);
  const MAPFResult r = cbs(wh.grid, starts, goals, 10.0);
  ASSERT_TRUE(r.success) << r.status;
  EXPECT_TRUE(findConflicts(wh.grid, r.paths).empty());
  long lb = 0;  // sum of individual shortest paths is a lower bound
  for (size_t i = 0; i < starts.size(); ++i) lb += wh.grid.bfs(goals[i])[static_cast<size_t>(starts[i])];
  EXPECT_GE(r.soc, lb);
}
