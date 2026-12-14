#include <gtest/gtest.h>

#include <cstdint>
#include <stdexcept>
#include <vector>

#include "wfo/grid.hpp"

using namespace wfo;

TEST(Grid, ParsesAndComputesBfs) {
  const Grid g = Grid::fromStrings({"....", ".##.", "...."});
  EXPECT_EQ(g.width, 4);
  EXPECT_EQ(g.height, 3);
  EXPECT_FALSE(g.isFree(g.id(1, 1)));
  const auto d = g.bfs(g.id(0, 0));
  EXPECT_EQ(d[static_cast<size_t>(g.id(3, 2))], 5);
  EXPECT_EQ(d[static_cast<size_t>(g.id(1, 1))], kInf);
  EXPECT_EQ(d[static_cast<size_t>(g.id(1, 2))], 3);
}

TEST(Grid, NeighborsRespectBoundsAndObstacles) {
  const Grid g = Grid::fromStrings({".#", ".."});
  auto nb = g.neighbors(g.id(0, 0));
  ASSERT_EQ(nb.size(), 1U);
  EXPECT_EQ(nb[0], g.id(0, 1));
}

TEST(Grid, ExtraBlockedCellsAreAvoided) {
  const Grid g = Grid::fromStrings({"...", "...", "..."});
  std::vector<uint8_t> extra(9, 0);
  extra[static_cast<size_t>(g.id(1, 0))] = 1;
  extra[static_cast<size_t>(g.id(1, 1))] = 1;
  const auto d = g.bfs(g.id(0, 0), &extra);
  EXPECT_EQ(d[static_cast<size_t>(g.id(2, 0))], 6);
}

TEST(Warehouse, LayoutIsConnectedAndHasStations) {
  const Warehouse wh = makeWarehouse(WarehouseParams{});
  const Grid& g = wh.grid;
  EXPECT_EQ(g.width, 60);
  EXPECT_EQ(g.height, 29);
  EXPECT_GT(wh.pickPoints.size(), 100U);
  EXPECT_FALSE(wh.packStations.empty());
  EXPECT_FALSE(wh.shipDocks.empty());
  EXPECT_FALSE(wh.chargers.empty());
  const auto d = g.bfs(wh.packStations.front());
  for (int v : g.freeCells()) EXPECT_LT(d[static_cast<size_t>(v)], kInf) << "cell " << v << " unreachable";
  for (int v : wh.pickPoints) EXPECT_TRUE(g.isFree(v));
}

TEST(Warehouse, RejectsInvalidParams) {
  WarehouseParams p;
  p.shelfLength = 0;
  EXPECT_THROW(makeWarehouse(p), std::invalid_argument);
}
