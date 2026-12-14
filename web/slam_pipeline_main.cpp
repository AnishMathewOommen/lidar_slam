// Native replay of an LSWC2 clip through the browser demo's two modules, as the page's worker
// runs them: RKO-LIO odometry (web/slam_web.cpp) and the graph_based_slam backend
// (web/slam_backend_web.cpp). Writes the odometry trajectory and the backend's optimized submap
// trajectory, so a WebAssembly run (web/replay_node.js --backend) can be compared with it.
//
//   slam_pipeline clip.lswc2 params.json backend_params.json odometry.tum submaps.tum
#include <cstdint>
#include <cstring>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

extern "C" {
int slam_create(const char* params_json);
void slam_add_imu(int32_t sec, uint32_t nsec, const double* values);
void slam_add_scan(int32_t sec, uint32_t nsec, uint32_t n, const int16_t* xyz, const uint16_t* dt);
int slam_output_count();
const double* slam_output_pose(int i);
int slam_output_point_count(int i);
const float* slam_output_points(int i);
void slam_clear_outputs();
int backend_create(const char* params_json);
int backend_add_frame(double time_s, const double* pose7, int n, const float* world_xyz);
int backend_submap_count();
int backend_loop_count();
const int* backend_loop_pair(int i);
int backend_optimization_count();
const char* backend_trajectory_tum();
}

namespace {

// Decodes n zigzag-delta uint16 values into out[i * stride].
template <typename T>
void zigzag_delta_decode(const uint16_t* src, uint32_t n, T* out, int stride) {
  int32_t value = 0;
  for (uint32_t i = 0; i < n; ++i) {
    const uint32_t z = src[i];
    value += int32_t(z >> 1) ^ -int32_t(z & 1);
    out[std::size_t(i) * stride] = T(value);
  }
}

std::string readFile(const char* path) {
  std::ifstream in(path, std::ios::binary);
  return std::string((std::istreambuf_iterator<char>(in)), {});
}

}  // namespace

int main(int argc, char** argv) {
  if (argc != 6) {
    std::cerr << "usage: slam_pipeline clip.lswc2 params.json backend_params.json "
                 "odometry.tum submaps.tum\n";
    return 2;
  }
  const std::string blob = readFile(argv[1]);
  if (blob.size() < 12 || blob.compare(0, 5, "LSWC2") != 0) {
    std::cerr << "not an uncompressed LSWC2 clip\n";
    return 2;
  }
  if (!slam_create(readFile(argv[2]).c_str())) return 1;
  if (!backend_create(readFile(argv[3]).c_str())) return 1;

  std::size_t off = 8;
  uint32_t json_len;
  std::memcpy(&json_len, &blob[off], 4);
  off += 4;
  const auto header = nlohmann::json::parse(blob.substr(off, json_len));
  off += json_len;
  const std::size_t n_imu = header.at("n_imu"), n_scans = header.at("n_scans");
  struct Imu {
    int32_t sec;
    uint32_t nsec;
    double v[6];
  };
  std::vector<Imu> imus(n_imu);
  for (auto& m : imus) {
    std::memcpy(&m.sec, &blob[off], 4);
    std::memcpy(&m.nsec, &blob[off + 4], 4);
    std::memcpy(m.v, &blob[off + 8], 48);
    off += 56;
  }
  std::ofstream odometry(argv[4]);
  odometry.precision(9);
  const auto drain = [&odometry]() {
    for (int i = 0; i < slam_output_count(); ++i) {
      const double* p = slam_output_pose(i);
      odometry << std::fixed << p[0];
      for (int j = 1; j < 8; ++j) odometry << ' ' << p[j];
      odometry << '\n';
      if (backend_add_frame(p[0], p + 1, slam_output_point_count(i), slam_output_points(i)) < 0) {
        return false;
      }
    }
    slam_clear_outputs();
    return true;
  };

  std::size_t next_imu = 0;
  auto stamp = [](int32_t s, uint32_t ns) { return int64_t(s) * 1000000000LL + ns; };
  std::vector<int16_t> xyz;
  std::vector<uint16_t> dt;
  std::vector<uint16_t> column;
  for (std::size_t k = 0; k < n_scans; ++k) {
    int32_t sec;
    uint32_t nsec, n;
    std::memcpy(&sec, &blob[off], 4);
    std::memcpy(&nsec, &blob[off + 4], 4);
    std::memcpy(&n, &blob[off + 8], 4);
    off += 12;
    xyz.resize(std::size_t(n) * 3);
    dt.resize(n);
    column.resize(n);
    for (int c = 0; c < 4; ++c) {
      std::memcpy(column.data(), &blob[off], std::size_t(n) * 2);
      off += std::size_t(n) * 2;
      if (c < 3) {
        zigzag_delta_decode(column.data(), n, xyz.data() + c, 3);
      } else {
        zigzag_delta_decode(column.data(), n, dt.data(), 1);
      }
    }
    while (next_imu < n_imu && stamp(imus[next_imu].sec, imus[next_imu].nsec) <= stamp(sec, nsec)) {
      slam_add_imu(imus[next_imu].sec, imus[next_imu].nsec, imus[next_imu].v);
      ++next_imu;
    }
    slam_add_scan(sec, nsec, n, xyz.data(), dt.data());
    if (!drain()) return 1;
  }
  while (next_imu < n_imu) {
    slam_add_imu(imus[next_imu].sec, imus[next_imu].nsec, imus[next_imu].v);
    ++next_imu;
  }
  if (!drain()) return 1;

  std::ofstream(argv[5]) << backend_trajectory_tum();
  std::cerr << "submaps " << backend_submap_count() << ", loop edges " << backend_loop_count()
            << ", optimizations " << backend_optimization_count() << "\n";
  for (int i = 0; i < backend_loop_count(); ++i) {
    const int* pair = backend_loop_pair(i);
    std::cerr << "  loop " << pair[0] << " -> " << pair[1] << "\n";
  }
  return 0;
}
