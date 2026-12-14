// Grid world and warehouse layout generator.
#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace wfo {

/// Distance value used for unreachable cells.
constexpr int kInf = 1 << 29;

using Path = std::vector<int>;  // cell index per timestep

/// 4-connected grid. Cells are indexed row-major: id = y * width + x.
struct Grid {
  int width = 0;
  int height = 0;
  std::vector<uint8_t> blocked;  // 1 = static obstacle (shelf / wall)

  Grid() = default;
  Grid(int w, int h);

  int size() const { return width * height; }
  int id(int x, int y) const { return y * width + x; }
  int xOf(int v) const { return v % width; }
  int yOf(int v) const { return v / width; }
  bool inBounds(int x, int y) const { return x >= 0 && y >= 0 && x < width && y < height; }
  bool isFree(int v) const { return v >= 0 && v < size() && blocked[static_cast<size_t>(v)] == 0; }
  bool adjacent(int u, int v) const;

  /// Free 4-neighbours of v (excluding v itself).
  void neighbors(int v, std::vector<int>& out) const;
  std::vector<int> neighbors(int v) const;
  std::vector<int> freeCells() const;

  /// Single-source BFS distances from `goal`. Cells set in `extraBlocked`
  /// (optional, same size as the grid) are treated as obstacles.
  std::vector<int> bfs(int goal, const std::vector<uint8_t>* extraBlocked = nullptr) const;

  /// Parse rows of characters: '#', '@' or 'T' are obstacles, anything else free.
  static Grid fromStrings(const std::vector<std::string>& rows);
  std::vector<std::string> toStrings() const;
};

struct WarehouseParams {
  int shelfBlocksX = 8;  // shelf blocks per row
  int shelfBlocksY = 8;  // shelf block rows
  int shelfLength = 5;   // shelf cells per block (x direction)
  int aisleWidth = 1;    // free rows between shelf blocks (y direction)
  int crossAisle = 2;    // free columns between shelf blocks (x direction)
  int margin = 3;        // free border around the shelf area
};

/// A generated warehouse: shelves are obstacles; pick points are the free aisle
/// cells directly above/below a shelf; pack stations sit on the left wall,
/// ship docks on the right wall and chargers on the bottom wall.
struct Warehouse {
  Grid grid;
  std::vector<int> pickPoints;
  std::vector<int> packStations;
  std::vector<int> shipDocks;
  std::vector<int> chargers;
  std::vector<std::string> render() const;
};

Warehouse makeWarehouse(const WarehouseParams& p);

}  // namespace wfo
