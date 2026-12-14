#include <gtest/gtest.h>

#include <algorithm>
#include <cstddef>

#include <random>
#include <set>
#include <tuple>
#include <vector>

#include "wfo/mapf.hpp"

using namespace wfo;

namespace {
Grid open3x3() { return Grid::fromStrings({"...", "...", "..."}); }
}  // namespace

TEST(Conflicts, DetectsVertexConflict) {
  const Grid g = open3x3();
  const std::vector<Path> paths = {{0, 1, 2}, {4, 1, 0}};
  const auto c = findConflicts(g, paths);
  ASSERT_EQ(c.size(), 1U);
  EXPECT_EQ(c[0].type, ConflictType::Vertex);
  EXPECT_EQ(c[0].t, 1);
  EXPECT_EQ(c[0].v1, 1);
}

TEST(Conflicts, DetectsSwapConflict) {
  const Grid g = open3x3();
  const std::vector<Path> paths = {{0, 1}, {1, 0}};
  const auto c = findConflicts(g, paths);
  ASSERT_EQ(c.size(), 1U);
  EXPECT_EQ(c[0].type, ConflictType::Edge);
  EXPECT_EQ(c[0].t, 1);
}

TEST(Conflicts, FollowingAndRotationAreAllowed) {
  const Grid g = open3x3();
  // a follows b along the top row.
  EXPECT_TRUE(findConflicts(g, {{0, 1, 2}, {1, 2, 5}}).empty());
  // 4-cycle rotation around the 2x2 block {0,1,4,3}.
  EXPECT_TRUE(findConflicts(g, {{0, 1}, {1, 4}, {4, 3}, {3, 0}}).empty());
}

TEST(Conflicts, AgentWaitingAtGoalBlocksLaterAgents) {
  const Grid g = open3x3();
  // Agent 0 finishes at cell 1 at t=1 and stays; agent 1 passes through at t=3.
  const std::vector<Path> paths = {{0, 1}, {8, 5, 2, 1, 0}};
  const auto c = findConflicts(g, paths);
  ASSERT_FALSE(c.empty());
  EXPECT_EQ(c[0].type, ConflictType::Vertex);
  EXPECT_EQ(c[0].t, 3);
}

TEST(Conflicts, DetectsInvalidMovesAndObstacles) {
  const Grid g = Grid::fromStrings({".#.", "...", "..."});
  auto c = findConflicts(g, {{0, 2}});  // teleport
  ASSERT_EQ(c.size(), 1U);
  EXPECT_EQ(c[0].type, ConflictType::InvalidMove);
  c = findConflicts(g, {{0, 1}});
  ASSERT_EQ(c.size(), 1U);
  EXPECT_EQ(c[0].type, ConflictType::Obstacle);
}

TEST(Conflicts, SumOfCostsIgnoresTrailingWaits) {
  EXPECT_EQ(sumOfCosts({{0, 1, 2, 2, 2}, {5, 5}}), 2);
  EXPECT_EQ(makespanOf({{0, 1, 2, 2, 2}, {5, 4, 4, 3}}), 3);
}

namespace {
// Naive O(n^2 T) reference: pairs of agents with a vertex or swap conflict.
std::set<std::tuple<int, int, int, int>> naiveConflicts(const std::vector<Path>& paths) {
  std::set<std::tuple<int, int, int, int>> out;  // (type, a, b, t) with a < b
  int horizon = 0;
  for (const auto& p : paths) horizon = std::max(horizon, static_cast<int>(p.size()));
  const int n = static_cast<int>(paths.size());
  for (int t = 0; t < horizon; ++t)
    for (int a = 0; a < n; ++a)
      for (int b = a + 1; b < n; ++b) {
        const Path& pa = paths[static_cast<size_t>(a)];
        const Path& pb = paths[static_cast<size_t>(b)];
        if (positionAt(pa, t) == positionAt(pb, t)) out.insert({0, a, b, t});
        if (t > 0 && positionAt(pa, t - 1) == positionAt(pb, t) && positionAt(pb, t - 1) == positionAt(pa, t) &&
            positionAt(pa, t) != positionAt(pa, t - 1))
          out.insert({1, a, b, t});
      }
  return out;
}
}  // namespace

TEST(Conflicts, MatchesNaiveCheckerOnRandomPlans) {
  // Random walks on an open 4x4 grid; compare the set of (type, pair, time)
  // conflicts. With three or more agents on one cell the fast checker reports
  // each newcomer against the first occupant, so compare on two-agent plans
  // for vertex conflicts and on all pairs for existence.
  const Grid g = Grid::fromStrings({"....", "....", "....", "...."});
  std::mt19937 rng(123);
  for (int trial = 0; trial < 500; ++trial) {
    const int n = 2 + trial % 3;
    std::vector<Path> paths(static_cast<size_t>(n));
    for (auto& p : paths) {
      std::uniform_int_distribution<int> cell(0, 15);
      std::uniform_int_distribution<int> len(1, 6);
      p.push_back(cell(rng));
      const int L = len(rng);
      for (int t = 0; t < L; ++t) {
        auto nb = g.neighbors(p.back());
        nb.push_back(p.back());
        std::uniform_int_distribution<size_t> pick(0, nb.size() - 1);
        p.push_back(nb[pick(rng)]);
      }
    }
    const auto ref = naiveConflicts(paths);
    const auto fast = findConflicts(g, paths);
    EXPECT_EQ(ref.empty(), fast.empty()) << "trial " << trial;
    if (n == 2) {
      std::set<std::tuple<int, int, int, int>> got;
      for (const auto& c : fast)
        got.insert({static_cast<int>(c.type), std::min(c.a1, c.a2), std::max(c.a1, c.a2), c.t});
      EXPECT_EQ(got, ref) << "trial " << trial;
    }
    const auto first = findConflicts(g, paths, true);
    EXPECT_EQ(first.empty(), ref.empty());
  }
}
