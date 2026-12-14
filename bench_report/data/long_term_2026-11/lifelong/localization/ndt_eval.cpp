// Scan-to-map NDT for the long-term localization check (development, roadmap).
//
//   ndt_eval MAP.bin JOBS.bin OUT.csv [RESOLUTION STEP EPSILON ITERATIONS]
//
// MAP.bin: float32 x y z rows (already downsampled). JOBS.bin: repeated records of
// uint32 id, uint32 n, 16 float64 (row-major initial pose), n * 3 float32 (scan points in the
// submap frame). For each job: PCL NDT (by default resolution 2.0 m, step 0.1, epsilon 0.01,
// 30 iterations, as Autoware's defaults) from the initial pose, then the share of scan points within 0.3 m of a
// map point at the result. Writes id, converged, iterations, transformation probability, inlier
// fraction and the result pose (16 values).
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/point_types.h>
#include <pcl/registration/ndt.h>

#include <cstdint>
#include <cstdlib>
#include <cstdio>
#include <vector>

int main(int argc, char** argv) {
  if (argc != 4 && argc != 8) return 2;
  const float resolution = argc == 8 ? std::atof(argv[4]) : 2.0f;
  const double step = argc == 8 ? std::atof(argv[5]) : 0.1;
  const double epsilon = argc == 8 ? std::atof(argv[6]) : 0.01;
  const int iterations = argc == 8 ? std::atoi(argv[7]) : 30;
  pcl::PointCloud<pcl::PointXYZ>::Ptr map(new pcl::PointCloud<pcl::PointXYZ>);
  {
    FILE* f = std::fopen(argv[1], "rb");
    if (!f) return 1;
    float v[3];
    while (std::fread(v, 4, 3, f) == 3) map->push_back(pcl::PointXYZ(v[0], v[1], v[2]));
    std::fclose(f);
  }
  pcl::NormalDistributionsTransform<pcl::PointXYZ, pcl::PointXYZ> ndt;
  ndt.setResolution(resolution);
  ndt.setStepSize(step);
  ndt.setTransformationEpsilon(epsilon);
  ndt.setMaximumIterations(iterations);
  ndt.setInputTarget(map);
  pcl::KdTreeFLANN<pcl::PointXYZ> tree;
  tree.setInputCloud(map);
  FILE* in = std::fopen(argv[2], "rb");
  FILE* out = std::fopen(argv[3], "w");
  if (!in || !out) return 1;
  std::uint32_t head[2];
  while (std::fread(head, 4, 2, in) == 2) {
    double pose[16];
    if (std::fread(pose, 8, 16, in) != 16) return 1;
    pcl::PointCloud<pcl::PointXYZ>::Ptr scan(new pcl::PointCloud<pcl::PointXYZ>);
    std::vector<float> buffer(3 * head[1]);
    if (std::fread(buffer.data(), 4, buffer.size(), in) != buffer.size()) return 1;
    for (std::uint32_t i = 0; i < head[1]; ++i)
      scan->push_back(pcl::PointXYZ(buffer[3 * i], buffer[3 * i + 1], buffer[3 * i + 2]));
    Eigen::Matrix4f guess;
    for (int r = 0; r < 4; ++r)
      for (int c = 0; c < 4; ++c) guess(r, c) = static_cast<float>(pose[4 * r + c]);
    ndt.setInputSource(scan);
    pcl::PointCloud<pcl::PointXYZ> aligned;
    ndt.align(aligned, guess);
    std::vector<int> index(1);
    std::vector<float> distance(1);
    std::size_t inliers = 0;
    for (const auto& p : aligned.points)
      if (tree.nearestKSearch(p, 1, index, distance) == 1 && distance[0] <= 0.09f) ++inliers;
    Eigen::Matrix4f result = ndt.getFinalTransformation();
    std::fprintf(out, "%u,%d,%d,%.6f,%.6f", head[0], ndt.hasConverged() ? 1 : 0,
                 ndt.getFinalNumIteration(), ndt.getTransformationProbability(),
                 aligned.empty() ? 0.0 : static_cast<double>(inliers) / aligned.size());
    for (int r = 0; r < 4; ++r)
      for (int c = 0; c < 4; ++c) std::fprintf(out, ",%.6f", result(r, c));
    std::fprintf(out, "\n");
  }
  std::fclose(in);
  std::fclose(out);
  return 0;
}
