// Python bindings for the C++ MAPF core.
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include <cstdint>
#include <vector>

#include "wfo/grid.hpp"
#include "wfo/mapf.hpp"

namespace py = pybind11;
using namespace wfo;

PYBIND11_MODULE(_wfo_core, m) {
  m.doc() = "warehouse-fleet-orchestrator C++ core: grid, CBS, prioritized planning, PIBT, LaCAM, conflict checker";
  m.attr("INF") = kInf;

  py::class_<Grid>(m, "Grid")
      .def(py::init<int, int>())
      .def_static("from_strings", &Grid::fromStrings)
      .def_readonly("width", &Grid::width)
      .def_readonly("height", &Grid::height)
      .def_property_readonly("size", &Grid::size)
      .def("id", &Grid::id)
      .def("xy", [](const Grid& g, int v) { return py::make_tuple(g.xOf(v), g.yOf(v)); })
      .def("is_free", &Grid::isFree)
      .def("set_blocked", [](Grid& g, int v, bool b) { g.blocked.at(static_cast<size_t>(v)) = b ? 1 : 0; })
      .def("neighbors", py::overload_cast<int>(&Grid::neighbors, py::const_))
      .def("free_cells", &Grid::freeCells)
      .def("bfs", [](const Grid& g, int goal) { return g.bfs(goal); })
      .def("to_strings", &Grid::toStrings);

  py::class_<WarehouseParams>(m, "WarehouseParams")
      .def(py::init<>())
      .def_readwrite("shelf_blocks_x", &WarehouseParams::shelfBlocksX)
      .def_readwrite("shelf_blocks_y", &WarehouseParams::shelfBlocksY)
      .def_readwrite("shelf_length", &WarehouseParams::shelfLength)
      .def_readwrite("aisle_width", &WarehouseParams::aisleWidth)
      .def_readwrite("cross_aisle", &WarehouseParams::crossAisle)
      .def_readwrite("margin", &WarehouseParams::margin);

  py::class_<Warehouse>(m, "Warehouse")
      .def_readonly("grid", &Warehouse::grid)
      .def_readonly("pick_points", &Warehouse::pickPoints)
      .def_readonly("pack_stations", &Warehouse::packStations)
      .def_readonly("ship_docks", &Warehouse::shipDocks)
      .def_readonly("chargers", &Warehouse::chargers)
      .def("render", &Warehouse::render);
  m.def("make_warehouse", &makeWarehouse, py::arg("params"));

  py::class_<MAPFResult>(m, "MAPFResult")
      .def_readonly("success", &MAPFResult::success)
      .def_readonly("status", &MAPFResult::status)
      .def_readonly("paths", &MAPFResult::paths)
      .def_readonly("soc", &MAPFResult::soc)
      .def_readonly("makespan", &MAPFResult::makespan)
      .def_readonly("runtime_ms", &MAPFResult::runtimeMs)
      .def_readonly("high_level_expanded", &MAPFResult::highLevelExpanded)
      .def_readonly("low_level_expanded", &MAPFResult::lowLevelExpanded);

  m.def(
      "find_conflicts",
      [](const Grid& g, const std::vector<Path>& paths, bool stopAtFirst) {
        py::list out;
        for (const auto& c : findConflicts(g, paths, stopAtFirst)) {
          static const char* names[] = {"vertex", "edge", "invalid_move", "obstacle"};
          out.append(py::dict(py::arg("type") = names[static_cast<int>(c.type)], py::arg("a1") = c.a1,
                              py::arg("a2") = c.a2, py::arg("t") = c.t, py::arg("v1") = c.v1, py::arg("v2") = c.v2));
        }
        return out;
      },
      py::arg("grid"), py::arg("paths"), py::arg("stop_at_first") = false);
  m.def("sum_of_costs", &sumOfCosts);

  m.def("cbs", &cbs, py::arg("grid"), py::arg("starts"), py::arg("goals"), py::arg("time_limit_s") = 10.0,
        py::arg("max_nodes") = 2000000, py::call_guard<py::gil_scoped_release>());
  m.def("prioritized", &prioritized, py::arg("grid"), py::arg("starts"), py::arg("goals"),
        py::arg("time_limit_s") = 10.0, py::arg("seed") = 0, py::call_guard<py::gil_scoped_release>());
  m.def("pibt_solve", &pibtSolve, py::arg("grid"), py::arg("starts"), py::arg("goals"), py::arg("max_steps") = 2000,
        py::arg("seed") = 0, py::call_guard<py::gil_scoped_release>());
  m.def("lacam", &lacam, py::arg("grid"), py::arg("starts"), py::arg("goals"), py::arg("time_limit_s") = 10.0,
        py::arg("seed") = 0, py::arg("max_nodes") = 2000000, py::call_guard<py::gil_scoped_release>());

  py::class_<PIBT>(m, "PIBT")
      .def(py::init<const Grid&, uint64_t>(), py::arg("grid"), py::arg("seed") = 0)
      .def(
          "step",
          [](PIBT& p, const std::vector<int>& pos, const std::vector<int>& goals, const std::vector<int>& fixed) {
            std::vector<uint8_t> f(fixed.begin(), fixed.end());
            return p.step(pos, goals, f);
          },
          py::arg("pos"), py::arg("goals"), py::arg("fixed") = std::vector<int>{})
      .def("set_blocked", &PIBT::setBlocked)
      .def_property_readonly("blocked_cells", &PIBT::blockedCells)
      .def("distance", &PIBT::distance)
      .def_property_readonly("priorities", &PIBT::priorities)
      .def("reset_priorities", &PIBT::resetPriorities);
}
