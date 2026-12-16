// Prints graph_based_slam's tiling of a point cloud (map_saver.hpp: computeGridBounds,
// cellIndexFor, makeCellFile, metadataHeader/Entry) as the metadata YAML /map_save writes, and each
// cell's file name and point count on stderr, so web/map_export_verify.py can compare the browser
// demo's Autoware map (docs/demo/map_export.js autowareMapFiles) with the C++ one.
//
//   g++ -std=c++17 -Iros/graph_based_slam/include web/autoware_tiles_check.cpp -o tiles
//   ./tiles points.f32 > metadata.yaml 2> cells.txt   (float32 x y z, non-finite points dropped)
//   ./tiles --projector LAT LON > map_projector_info.yaml   (projectorInfoYaml with a GNSS origin)
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iostream>
#include <map>
#include <string>
#include <utility>
#include <vector>

#include "graph_based_slam/map_saver.hpp"

int main(int argc, char ** argv)
{
  if (argc == 4 && std::string(argv[1]) == "--projector") {
    std::cout << graphslam::map_saver::projectorInfoYaml(true, std::stod(argv[2]), std::stod(argv[3]));
    return 0;
  }
  if (argc != 2) {
    std::cerr << "usage: autoware_tiles_check points.f32\n";
    return 2;
  }
  std::ifstream in(argv[1], std::ios::binary | std::ios::ate);
  const std::size_t bytes = static_cast<std::size_t>(in.tellg());
  in.seekg(0);
  std::vector<float> raw(bytes / sizeof(float));
  in.read(reinterpret_cast<char *>(raw.data()), static_cast<std::streamsize>(raw.size() * sizeof(float)));
  std::vector<float> p;
  for (std::size_t i = 0; i + 2 < raw.size(); i += 3) {
    if (std::isfinite(raw[i]) && std::isfinite(raw[i + 1]) && std::isfinite(raw[i + 2])) {
      p.insert(p.end(), {raw[i], raw[i + 1], raw[i + 2]});
    }
  }
  float min_x = INFINITY, min_y = INFINITY, max_x = -INFINITY, max_y = -INFINITY;
  for (std::size_t i = 0; i < p.size(); i += 3) {
    min_x = std::min(min_x, p[i]); max_x = std::max(max_x, p[i]);
    min_y = std::min(min_y, p[i + 1]); max_y = std::max(max_y, p[i + 1]);
  }
  using namespace graphslam::map_saver;
  const GridConfig grid;
  const GridBounds bounds = computeGridBounds(min_x, min_y, max_x, max_y, grid);
  std::map<std::pair<int, int>, std::size_t> cells;
  for (std::size_t i = 0; i < p.size(); i += 3) {
    ++cells[cellIndexFor(p[i], p[i + 1], bounds, grid)];
  }
  std::cout << metadataHeader(grid);
  for (const auto & [key, count] : cells) {
    const CellFile cell = makeCellFile(key, bounds, grid);
    std::cout << metadataEntry(cell);
    std::cerr << cell.filename << " " << count << "\n";
  }
  return 0;
}
