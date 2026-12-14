#include <gtest/gtest.h>

#include <algorithm>
#include <cstddef>
#include <random>
#include <vector>

#include "brute_force.hpp"
#include "wfo/mapf.hpp"

using namespace wfo;

namespace {

void expectValidSolution(const Grid& g, const std::vector<int>& starts, const std::vector<int>& goals,
                         const MAPFResult& r) {
  ASSERT_TRUE(r.success) << r.status;
  ASSERT_EQ(r.paths.size(), starts.size());
  EXPECT_TRUE(findConflicts(g, r.paths).empty());
  for (size_t i = 0; i < starts.size(); ++i) {
    EXPECT_EQ(r.paths[i].front(), starts[i]);
    EXPECT_EQ(r.paths[i].back(), goals[i]);
  }
}

}  // namespace

TEST(LaCAM, SolvesCorridorSwapThatLivelocksPibt) {
  // One-cell-wide corridor between two open columns: the agents must swap
  // their order, so one of them has to step aside in a side column.
  const Grid g = Grid::fromStrings({".#######.", ".........", ".#######."});
  const std::vector<int> starts{g.id(3, 1), g.id(4, 1)};
  const std::vector<int> goals{g.id(6, 1), g.id(3, 1)};
  const MAPFResult r = lacam(g, starts, goals, 5.0, 0);
  expectValidSolution(g, starts, goals, r);
}

TEST(LaCAM, CompleteOnRandomSmallInstances) {
  // LaCAM must find a solution exactly when the exhaustive search does, and
  // report "infeasible" otherwise (the state space is small enough to exhaust).
  std::mt19937 rng(17);
  int feasible = 0;
  int infeasible = 0;
  for (int trial = 0; trial < 150; ++trial) {
    const int agents = 2 + trial % 2;
    wfo_test::Instance in = wfo_test::randomInstance(rng, 3 + trial % 3, 3, agents, 0.25);
    if (in.starts.empty()) continue;
    const long bf = wfo_test::bruteForceSoc(in.g, in.starts, in.goals);
    const MAPFResult r = lacam(in.g, in.starts, in.goals, 5.0, static_cast<uint64_t>(trial));
    if (bf < 0) {
      EXPECT_FALSE(r.success) << "trial " << trial;
      EXPECT_EQ(r.status, "infeasible") << "trial " << trial;
      ++infeasible;
    } else {
      expectValidSolution(in.g, in.starts, in.goals, r);
      EXPECT_GE(r.soc, bf) << "trial " << trial;  // never better than optimal
      ++feasible;
    }
  }
  EXPECT_GE(feasible, 50);
  EXPECT_GE(infeasible, 3);
}

TEST(LaCAM, SolvesBusyWarehouseInstances) {
  const Warehouse wh = makeWarehouse(WarehouseParams{});
  for (unsigned seed = 0; seed < 3; ++seed) {
    std::mt19937 rng(seed);
    auto cells = wh.grid.freeCells();
    std::shuffle(cells.begin(), cells.end(), rng);
    std::vector<int> starts(cells.begin(), cells.begin() + 150);
    std::shuffle(cells.begin(), cells.end(), rng);
    std::vector<int> goals(cells.begin(), cells.begin() + 150);
    const MAPFResult r = lacam(wh.grid, starts, goals, 30.0, seed);
    expectValidSolution(wh.grid, starts, goals, r);
  }
}
