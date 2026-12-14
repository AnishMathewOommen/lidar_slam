// Velodyne packets (velodyne_msgs/msg/VelodyneScan) for the browser, decoded as lidarslam_core's
// python_velodyne.cpp and velodyne_transform_node do (organize_cloud false, no fixed frame): the
// vendored velodyne_pointcloud decoder (lidarslam_core/third_party/velodyne_pointcloud, BSD-3)
// compiled into the odometry module (web/build_wasm.sh). One unorganized cloud per scan with
// x, y, z, intensity (float32), ring (uint16) and time (float32 seconds from the scan stamp), which
// the page hands to slam_add_cloud like any PointCloud2.
//
//   velodyne_create(calibration_json, model, min_range, max_range, view_direction, view_width)
//       calibration_json: {"scalars": {name: text}, "lasers": [{field: text}]}, the calibration
//       YAML with every scalar kept as written (docs/demo/velodyne_calibrations.json)
//   velodyne_decode(sec, nsec, n, packets)  packets: n x (int32 sec, uint32 nsec, uint8[1206])
//       -> points of the scan; velodyne_cloud() its bytes (22 per point), velodyne_fields_json()
#include <cstdint>
#include <cstring>
#include <iostream>
#include <memory>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

#include "velodyne_pointcloud/datacontainerbase.hpp"
#include "velodyne_pointcloud/rawdata.hpp"

#ifdef __EMSCRIPTEN__
#include <emscripten/emscripten.h>
#define VAPI extern "C" EMSCRIPTEN_KEEPALIVE
#else
#define VAPI extern "C"
#endif

namespace {

constexpr std::size_t kPacketBytes = 1206;
constexpr uint32_t kPointStep = 22;  // x y z intensity (float32), ring (uint16), time (float32)

// python_velodyne.cpp's PointcloudXYZIRT: in-range points, packed.
class Cloud final : public velodyne_rawdata::DataContainerBase {
public:
  Cloud(double min_range, double max_range) : min_range_(min_range), max_range_(max_range) {}
  void newLine() override {}
  void addPoint(float x, float y, float z, const uint16_t ring, const float distance, const float intensity,
                const float time) override {
    if (!(distance >= min_range_ && distance <= max_range_)) return;
    const std::size_t at = data.size();
    data.resize(at + kPointStep);
    uint8_t* p = data.data() + at;
    std::memcpy(p + 0, &x, 4);
    std::memcpy(p + 4, &y, 4);
    std::memcpy(p + 8, &z, 4);
    std::memcpy(p + 12, &intensity, 4);
    std::memcpy(p + 16, &ring, 2);
    std::memcpy(p + 18, &time, 4);
  }
  std::vector<uint8_t> data;

private:
  double min_range_;
  double max_range_;
};

struct Decoder {
  std::unique_ptr<velodyne_rawdata::RawData> raw;
  double min_range = 0.9;
  double max_range = 200.0;
  std::vector<uint8_t> cloud;
};
std::unique_ptr<Decoder> g_velodyne;

}  // namespace

VAPI int velodyne_create(const char* calibration_json, const char* model, double min_range, double max_range,
                         double view_direction, double view_width) {
  try {
    const auto j = nlohmann::json::parse(calibration_json);
    velodyne_pointcloud::CalibrationDocument document;
    for (const auto& [name, value] : j.at("scalars").items()) document.scalars[name] = value.get<std::string>();
    for (const auto& laser : j.at("lasers")) {
      std::map<std::string, std::string> fields;
      for (const auto& [field, value] : laser.items()) fields[field] = value.get<std::string>();
      document.lasers.push_back(std::move(fields));
    }
    auto decoder = std::make_unique<Decoder>();
    decoder->raw = std::make_unique<velodyne_rawdata::RawData>(document, model);
    decoder->raw->setParameters(min_range, max_range, view_direction, view_width);
    decoder->min_range = min_range;
    decoder->max_range = max_range;
    g_velodyne = std::move(decoder);
    return g_velodyne->raw->numLasers();
  } catch (const std::exception& e) {
    std::cerr << "velodyne_create: " << e.what() << "\n";
    return 0;
  }
}

// Returns the number of points, or -1.
VAPI int velodyne_decode(int32_t sec, uint32_t nsec, uint32_t n, const uint8_t* packets) {
  try {
    Cloud cloud(g_velodyne->min_range, g_velodyne->max_range);
    cloud.data.reserve(std::size_t(n) * std::size_t(g_velodyne->raw->scansPerPacket()) * kPointStep);
    builtin_interfaces::msg::Time stamp;
    stamp.sec = sec;
    stamp.nanosec = nsec;
    const rclcpp::Time scan_start(stamp);
    velodyne_msgs::msg::VelodynePacket packet;
    for (uint32_t i = 0; i < n; ++i) {
      const uint8_t* p = packets + std::size_t(i) * (8 + kPacketBytes);
      std::memcpy(&packet.stamp.sec, p, 4);
      std::memcpy(&packet.stamp.nanosec, p + 4, 4);
      std::memcpy(packet.data.data(), p + 8, kPacketBytes);
      g_velodyne->raw->unpack(packet, cloud, scan_start);
    }
    g_velodyne->cloud = std::move(cloud.data);
    return int(g_velodyne->cloud.size() / kPointStep);
  } catch (const std::exception& e) {
    std::cerr << "velodyne_decode: " << e.what() << "\n";
    return -1;
  }
}

VAPI const uint8_t* velodyne_cloud() { return g_velodyne->cloud.data(); }
VAPI const char* velodyne_fields_json() {
  return R"([{"name":"x","offset":0,"datatype":7,"count":1},{"name":"y","offset":4,"datatype":7,"count":1},)"
         R"({"name":"z","offset":8,"datatype":7,"count":1},{"name":"intensity","offset":12,"datatype":7,"count":1},)"
         R"({"name":"ring","offset":16,"datatype":4,"count":1},{"name":"time","offset":18,"datatype":7,"count":1}])";
}

#ifdef VELODYNE_WEB_MAIN
// Native build for web/velodyne_check.js: decodes scans written by it and prints each cloud's
// bytes in hex, so the WebAssembly decoding can be compared byte for byte.
//   ./velodyne_native calibration.json MODEL scans.bin > clouds.txt
//   scans.bin: per scan int32 sec, uint32 nsec, uint32 n, then n packets
#include <fstream>
#include <iterator>
int main(int argc, char** argv) {
  if (argc != 4) return 2;
  std::ifstream c(argv[1]);
  const std::string calibration((std::istreambuf_iterator<char>(c)), {});
  if (!velodyne_create(calibration.c_str(), argv[2], 0.9, 200.0, 0.0, 6.283185307179586)) return 1;
  std::ifstream in(argv[3], std::ios::binary);
  const std::vector<uint8_t> blob((std::istreambuf_iterator<char>(in)), {});
  for (std::size_t off = 0; off + 12 <= blob.size();) {
    int32_t sec;
    uint32_t nsec, n;
    std::memcpy(&sec, &blob[off], 4);
    std::memcpy(&nsec, &blob[off + 4], 4);
    std::memcpy(&n, &blob[off + 8], 4);
    off += 12;
    const int points = velodyne_decode(sec, nsec, n, &blob[off]);
    off += std::size_t(n) * (8 + kPacketBytes);
    std::cout << points << " ";
    for (std::size_t i = 0; i < g_velodyne->cloud.size(); ++i) {
      static const char* hex = "0123456789abcdef";
      std::cout << hex[g_velodyne->cloud[i] >> 4] << hex[g_velodyne->cloud[i] & 15];
    }
    std::cout << "\n";
  }
  return 0;
}
#endif
