#include "wfo/grid.hpp"

#include <cstdlib>
#include <deque>
#include <stdexcept>
#include <string>
#include <vector>

namespace wfo {

namespace {
constexpr int kDx[4] = {1, -1, 0, 0};
constexpr int kDy[4] = {0, 0, 1, -1};
}  // namespace

Grid::Grid(int w, int h) : width(w), height(h) {
  if (w <= 0 || h <= 0) throw std::invalid_argument("grid dimensions must be positive");
  blocked.assign(static_cast<size_t>(w) * static_cast<size_t>(h), 0);
}

bool Grid::adjacent(int u, int v) const { return std::abs(xOf(u) - xOf(v)) + std::abs(yOf(u) - yOf(v)) == 1; }

void Grid::neighbors(int v, std::vector<int>& out) const {
  out.clear();
  const int x = xOf(v);
  const int y = yOf(v);
  for (int k = 0; k < 4; ++k) {
    const int nx = x + kDx[k];
    const int ny = y + kDy[k];
    if (!inBounds(nx, ny)) continue;
    const int u = id(nx, ny);
    if (blocked[static_cast<size_t>(u)] == 0) out.push_back(u);
  }
}

std::vector<int> Grid::neighbors(int v) const {
  std::vector<int> out;
  neighbors(v, out);
  return out;
}

std::vector<int> Grid::freeCells() const {
  std::vector<int> out;
  for (int v = 0; v < size(); ++v)
    if (blocked[static_cast<size_t>(v)] == 0) out.push_back(v);
  return out;
}

std::vector<int> Grid::bfs(int goal, const std::vector<uint8_t>* extraBlocked) const {
  std::vector<int> dist(static_cast<size_t>(size()), kInf);
  auto open = [&](int v) {
    return isFree(v) && (extraBlocked == nullptr || (*extraBlocked)[static_cast<size_t>(v)] == 0);
  };
  if (!open(goal)) return dist;
  std::deque<int> q;
  dist[static_cast<size_t>(goal)] = 0;
  q.push_back(goal);
  std::vector<int> nb;
  while (!q.empty()) {
    const int v = q.front();
    q.pop_front();
    neighbors(v, nb);
    for (int u : nb) {
      if (!open(u) || dist[static_cast<size_t>(u)] != kInf) continue;
      dist[static_cast<size_t>(u)] = dist[static_cast<size_t>(v)] + 1;
      q.push_back(u);
    }
  }
  return dist;
}

Grid Grid::fromStrings(const std::vector<std::string>& rows) {
  if (rows.empty() || rows[0].empty()) throw std::invalid_argument("empty map");
  Grid g(static_cast<int>(rows[0].size()), static_cast<int>(rows.size()));
  for (int y = 0; y < g.height; ++y) {
    if (static_cast<int>(rows[static_cast<size_t>(y)].size()) != g.width)
      throw std::invalid_argument("ragged map rows");
    for (int x = 0; x < g.width; ++x) {
      const char c = rows[static_cast<size_t>(y)][static_cast<size_t>(x)];
      g.blocked[static_cast<size_t>(g.id(x, y))] = (c == '#' || c == '@' || c == 'T') ? 1 : 0;
    }
  }
  return g;
}

std::vector<std::string> Grid::toStrings() const {
  std::vector<std::string> rows(static_cast<size_t>(height), std::string(static_cast<size_t>(width), '.'));
  for (int v = 0; v < size(); ++v)
    if (blocked[static_cast<size_t>(v)] != 0) rows[static_cast<size_t>(yOf(v))][static_cast<size_t>(xOf(v))] = '#';
  return rows;
}

std::vector<std::string> Warehouse::render() const {
  auto rows = grid.toStrings();
  auto mark = [&](const std::vector<int>& cells, char c) {
    for (int v : cells) rows[static_cast<size_t>(grid.yOf(v))][static_cast<size_t>(grid.xOf(v))] = c;
  };
  mark(pickPoints, 'k');
  mark(packStations, 'P');
  mark(shipDocks, 'S');
  mark(chargers, 'C');
  return rows;
}

Warehouse makeWarehouse(const WarehouseParams& p) {
  if (p.shelfBlocksX <= 0 || p.shelfBlocksY <= 0 || p.shelfLength <= 0 || p.aisleWidth <= 0 || p.crossAisle <= 0 ||
      p.margin < 2)
    throw std::invalid_argument("invalid warehouse parameters");
  constexpr int kBlockH = 2;  // a block is two back-to-back shelf rows
  const int w = 2 * p.margin + p.shelfBlocksX * p.shelfLength + (p.shelfBlocksX - 1) * p.crossAisle;
  const int h = 2 * p.margin + p.shelfBlocksY * kBlockH + (p.shelfBlocksY - 1) * p.aisleWidth;
  Warehouse wh;
  wh.grid = Grid(w, h);
  Grid& g = wh.grid;
  for (int by = 0; by < p.shelfBlocksY; ++by) {
    for (int bx = 0; bx < p.shelfBlocksX; ++bx) {
      const int x0 = p.margin + bx * (p.shelfLength + p.crossAisle);
      const int y0 = p.margin + by * (kBlockH + p.aisleWidth);
      for (int dy = 0; dy < kBlockH; ++dy)
        for (int dx = 0; dx < p.shelfLength; ++dx) g.blocked[static_cast<size_t>(g.id(x0 + dx, y0 + dy))] = 1;
    }
  }
  // Pick points: free cells with a shelf directly above or below.
  for (int v = 0; v < g.size(); ++v) {
    if (!g.isFree(v)) continue;
    const int x = g.xOf(v);
    const int y = g.yOf(v);
    const bool shelfAbove = g.inBounds(x, y - 1) && !g.isFree(g.id(x, y - 1));
    const bool shelfBelow = g.inBounds(x, y + 1) && !g.isFree(g.id(x, y + 1));
    if (shelfAbove || shelfBelow) wh.pickPoints.push_back(v);
  }
  for (int y = p.margin; y < h - p.margin; y += 3) {
    wh.packStations.push_back(g.id(0, y));
    wh.shipDocks.push_back(g.id(w - 1, y));
  }
  for (int x = p.margin; x < w - p.margin; x += 4) wh.chargers.push_back(g.id(x, h - 1));
  return wh;
}

}  // namespace wfo
