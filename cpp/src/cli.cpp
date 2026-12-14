// Minimal command-line front end: solve one random instance on the default
// warehouse and print a JSON line. Usage: wfo_cli <cbs|pp|pibt|lacam> <agents> [seed] [time_limit_s]
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <random>
#include <string>
#include <vector>

#include "wfo/grid.hpp"
#include "wfo/mapf.hpp"

int main(int argc, char** argv) {
  if (argc < 3) {
    std::fprintf(stderr, "usage: %s <cbs|pp|pibt|lacam> <agents> [seed] [time_limit_s]\n", argv[0]);
    return 2;
  }
  const std::string algo = argv[1];
  const int n = std::atoi(argv[2]);
  const unsigned seed = argc > 3 ? static_cast<unsigned>(std::atoi(argv[3])) : 0U;
  const double limit = argc > 4 ? std::atof(argv[4]) : 10.0;
  const wfo::Warehouse wh = wfo::makeWarehouse(wfo::WarehouseParams{});
  std::vector<int> cells = wh.grid.freeCells();
  if (n <= 0 || n > static_cast<int>(cells.size())) {
    std::fprintf(stderr, "agents must be between 1 and %zu\n", cells.size());
    return 2;
  }
  std::mt19937 rng(seed);
  std::shuffle(cells.begin(), cells.end(), rng);
  std::vector<int> starts(cells.begin(), cells.begin() + n);
  std::shuffle(cells.begin(), cells.end(), rng);
  std::vector<int> goals(cells.begin(), cells.begin() + n);
  wfo::MAPFResult r;
  if (algo == "cbs")
    r = wfo::cbs(wh.grid, starts, goals, limit);
  else if (algo == "pp")
    r = wfo::prioritized(wh.grid, starts, goals, limit, seed);
  else if (algo == "lacam")
    r = wfo::lacam(wh.grid, starts, goals, limit, seed);
  else
    r = wfo::pibtSolve(wh.grid, starts, goals, 5000, seed);
  const size_t conflicts = r.success ? wfo::findConflicts(wh.grid, r.paths).size() : 0;
  std::printf(
      "{\"algo\":\"%s\",\"agents\":%d,\"seed\":%u,\"status\":\"%s\",\"soc\":%ld,\"makespan\":%d,"
      "\"runtime_ms\":%.3f,\"conflicts\":%zu}\n",
      algo.c_str(), n, seed, r.status.c_str(), r.soc, r.makespan, r.runtimeMs, conflicts);
  return r.success ? 0 : 1;
}
