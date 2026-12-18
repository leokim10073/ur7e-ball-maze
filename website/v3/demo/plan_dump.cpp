// Dumps every stage of the planner for one level as JSON. Input: plain text made from the YAML fixture.
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include "maze_planning/blocked.hpp"
#include "maze_planning/clearance.hpp"
#include "maze_planning/grid_planner.hpp"
#include "maze_planning/route.hpp"
using namespace maze_planning;
int main(int argc, char ** argv)
{
  std::ifstream in(argv[1]);
  Grid g; int nh; in >> g.width >> g.height >> g.resolution >> g.origin_x >> g.origin_y;
  g.data.resize(g.width * g.height);
  for (auto & v : g.data) {int x; in >> x; v = static_cast<int8_t>(x);}
  in >> nh; std::vector<Circle> holes(nh);
  for (auto & h : holes) {in >> h.x >> h.y >> h.radius;}
  std::array<double, 2> start; Circle goal;
  in >> start[0] >> start[1] >> goal.x >> goal.y >> goal.radius;
  PlannerParams p; if (argc > 2) {p.clearance_weight = atof(argv[2]);}
  const auto cl = clearance_map(g);
  const auto bl = blocked_cells(g, cl, holes, p);
  const auto path = plan_grid_path(g, holes, start, goal, p);
  const auto verts = shortcut_cells(g, cl, bl, path.cells, p);
  const auto segs = split_segments(g, bl, verts);
  const auto route = build_route(g, holes, path, p);
  std::printf("{\"w\":%d,\"h\":%d,\"res\":%g,\"ox\":%g,\"oy\":%g,\"found\":%d,\"lead_in\":%zu,\n", g.width, g.height, g.resolution, g.origin_x, g.origin_y, path.found, path.lead_in);
  std::printf("\"start\":[%g,%g],\"goal\":[%g,%g,%g],\n\"holes\":[", start[0], start[1], goal.x, goal.y, goal.radius);
  for (size_t i = 0; i < holes.size(); ++i) {std::printf("%s[%g,%g,%g]", i ? "," : "", holes[i].x, holes[i].y, holes[i].radius);}
  std::printf("],\n\"wall\":[");
  for (size_t i = 0; i < g.data.size(); ++i) {std::printf("%s%d", i ? "," : "", is_obstacle(g.data[i]) ? 1 : 0);}
  std::printf("],\n\"blocked\":[");
  for (size_t i = 0; i < bl.size(); ++i) {std::printf("%s%d", i ? "," : "", bl[i]);}
  std::printf("],\n\"clear_mm\":[");
  for (size_t i = 0; i < cl.size(); ++i) {std::printf("%s%.1f", i ? "," : "", cl[i] * 1000);}
  std::printf("],\n\"cells\":[");
  for (size_t i = 0; i < path.cells.size(); ++i) {std::printf("%s[%d,%d]", i ? "," : "", path.cells[i][0], path.cells[i][1]);}
  std::printf("],\n\"verts\":[");
  for (size_t i = 0; i < verts.size(); ++i) {std::printf("%s[%d,%d]", i ? "," : "", verts[i][0], verts[i][1]);}
  std::printf("],\n\"segs\":[");
  for (size_t i = 0; i < segs.size(); ++i) {std::printf("%s[%d,%d,%d,%d]", i ? "," : "", segs[i][0], segs[i][1], segs[i][2], segs[i][3]);}
  std::printf("],\n\"corridors\":[");
  for (size_t i = 0; i < route.corridors.size(); ++i) {const auto & k = route.corridors[i]; std::printf("%s[%.4f,%.4f,%.4f,%.4f]", i ? "," : "", k.x_min, k.x_max, k.y_min, k.y_max);}
  std::printf("],\n\"points\":[");
  for (size_t i = 0; i < route.points.size(); ++i) {std::printf("%s[%.4f,%.4f]", i ? "," : "", route.points[i][0], route.points[i][1]);}
  std::printf("],\n\"length\":%.4f}\n", route.arc_length.empty() ? 0.0 : route.arc_length.back());
}
