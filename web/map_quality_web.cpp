// The browser's map-quality check: graph_based_slam's map_quality_metrics.hpp (Mean Map Entropy,
// plane thickness over adaptive-voxel planar patches, density), the code behind
// `map_quality_report` and scripts/run_map_quality_check.sh, compiled into the backend module
// (web/build_wasm_backend.sh). The report is the same YAML map_quality_report writes; for the
// page's quality view every evaluated point also gets the thickness of the planar patch it belongs
// to (or -1 off planes).
//
//   quality_compute(n, xyz, downsample) -> evaluated points (or -1)
//   quality_report_yaml()                -> map_quality_report.yaml text
//   quality_points() / quality_values()  -> the evaluated points (x y z float) and their thickness
#include <cmath>
#include <cstdint>
#include <iostream>
#include <string>
#include <vector>

#include "graph_based_slam/map_quality_metrics.hpp"

#ifdef __EMSCRIPTEN__
#include <emscripten/emscripten.h>
#define API extern "C" EMSCRIPTEN_KEEPALIVE
#else
#define API extern "C"
#endif

namespace {
std::string g_yaml;
std::vector<float> g_points;
std::vector<float> g_values;
}  // namespace

API int quality_compute(int n, const float* xyz, double downsample_voxel_size) {
  try {
    graphslam::map_quality::MapQualityConfig config;
    config.downsample_voxel_size = downsample_voxel_size;
    std::vector<Eigen::Vector3d> input;
    input.reserve(std::size_t(n));
    for (int i = 0; i < n; ++i) {
      const float x = xyz[3 * i], y = xyz[3 * i + 1], z = xyz[3 * i + 2];
      if (std::isfinite(x) && std::isfinite(y) && std::isfinite(z)) input.emplace_back(x, y, z);
    }
    const auto report = graphslam::map_quality::computeMapQuality(input, config);
    g_yaml.clear();
    for (const auto& line : graphslam::map_quality::reportYamlLines(report, config)) g_yaml += line + "\n";

    // The evaluated points (as computeMapQuality sees them) and their patches' thickness.
    const auto points = graphslam::map_quality::downsampleByVoxelCentroid(input, config.downsample_voxel_size);
    auto plane_config = config.plane_config;
    plane_config.collect_point_indices = true;
    const auto planes = graphslam::plane_extraction::extractPlanarPatches(points, plane_config);
    const auto& indices = planes.patch_point_indices;
    g_points.assign(points.size() * 3, 0.0f);
    g_values.assign(points.size(), -1.0f);
    for (std::size_t i = 0; i < points.size(); ++i) {
      for (int k = 0; k < 3; ++k) g_points[3 * i + std::size_t(k)] = float(points[i][k]);
    }
    for (std::size_t p = 0; p < planes.patches.size() && p < indices.size(); ++p) {
      for (const int i : indices[p]) g_values[std::size_t(i)] = float(planes.patches[p].thickness_rms);
    }
    return int(points.size());
  } catch (const std::exception& e) {
    std::cerr << "quality_compute: " << e.what() << "\n";
    return -1;
  }
}

API const char* quality_report_yaml() { return g_yaml.c_str(); }
API const float* quality_points() { return g_points.data(); }
API const float* quality_values() { return g_values.data(); }

#ifdef MAP_QUALITY_WEB_MAIN
// Native build for web/map_quality_check.js: the same code on the same points, so the WebAssembly
// report can be compared byte for byte.
//   g++ -std=c++17 -O2 -DMAP_QUALITY_WEB_MAIN -Iros/graph_based_slam/include -I<eigen> \
//     web/map_quality_web.cpp -o map_quality_native
//   ./map_quality_native points.f32 DOWNSAMPLE > report.yaml
#include <fstream>
int main(int argc, char** argv) {
  if (argc != 3) {
    std::cerr << "usage: map_quality_native points.f32 downsample\n";
    return 2;
  }
  std::ifstream in(argv[1], std::ios::binary | std::ios::ate);
  std::vector<float> xyz(std::size_t(in.tellg()) / sizeof(float));
  in.seekg(0);
  in.read(reinterpret_cast<char*>(xyz.data()), std::streamsize(xyz.size() * sizeof(float)));
  if (quality_compute(int(xyz.size() / 3), xyz.data(), std::stod(argv[2])) < 0) return 1;
  std::cout << quality_report_yaml();
  return 0;
}
#endif
