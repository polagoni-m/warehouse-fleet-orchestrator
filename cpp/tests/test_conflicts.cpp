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

