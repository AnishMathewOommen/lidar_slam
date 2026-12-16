// The graph_based_slam backend for the browser demo: GraphSlamApplication (loop search over the
// submaps, loop-edge set, g2o pose-graph optimization) behind a small C API, single-threaded.
//
// The page feeds it every RKO-LIO odometry output (pose and deskewed scan, web/slam_web.cpp). As
// graph_slam_offline_runner does (offline_pipeline.cpp), a submap is made each time the odometry
// has moved submap_distance_threshold from the last one, holding that output's scan in the body
// frame; every new submap runs the loop search of GraphSlamApplication::processSubmaps, and the
// pose graph is optimized whenever a loop edge is added. The page then moves each submap's points
// by its correction (optimized pose x odometry pose^-1).
//
// The page can also edit the loop edges once it sees them: a loop edge the user rejects is dropped
// from the graph, and so is any later one the search finds between the same places (within
// loop_edge_dedup_index_window submaps of both ends); a loop the user asks for between two submaps
// is registered (the same registration as the loop search, from the submaps' current optimized
// poses) and added. Each edit optimizes the graph again. Without edits the graph is the one
// GraphSlamApplication::optimize builds.
//
// web/slam_pipeline_main.cpp replays a clip through odometry and this backend natively, so a
// WebAssembly run can be compared with a native one (web/README.md).
#include <pcl/filters/voxel_grid.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <pcl/common/transforms.h>

#include <algorithm>
#include <map>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <iostream>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

#include "graph_based_slam/graph_slam_application.hpp"
#include "graph_based_slam/registration_factory.hpp"
#include "graph_based_slam/submap_creation.hpp"
#include "graph_based_slam/target_cloud_cache.hpp"

#ifdef __EMSCRIPTEN__
#include <emscripten/emscripten.h>
#define API extern "C" EMSCRIPTEN_KEEPALIVE
#else
#define API extern "C"
#endif

namespace {

using Cloud = pcl::PointCloud<pcl::PointXYZI>;
using LoopEdge = graphslam::GraphSlamApplication::LoopEdge;

// A loop edge as the graph uses it: the search's or the user's.
struct GraphLoop {
  LoopEdge edge;
  bool manual = false;
};

template <typename T>
T value(const nlohmann::json& j, const char* name, const T& fallback) {
  return j.contains(name) && !j.at(name).is_null() ? j.at(name).get<T>() : fallback;
}

// graph_based_slam's defaults (graph_slam_config.hpp, param/graphbasedslam.yaml) for the
// parameters the page can set; graph_slam_composition.cpp maps them the same way.
struct BackendParams {
  double submap_distance_threshold = 1.5;
  double submap_voxel_leaf_size = 0.2;  // the stored scan; the loop search filters again
  graphslam::GraphSlamApplicationConfig app;
  graphslam::pose_graph::AdjacentEdgeConfig adjacent;
  graphslam::pose_graph::LoopEdgeConfig loop;
  int iterations = 10;

  explicit BackendParams(const nlohmann::json& j) {
    submap_distance_threshold = value(j, "submap_distance_threshold", submap_distance_threshold);
    submap_voxel_leaf_size = value(j, "submap_voxel_leaf_size", submap_voxel_leaf_size);
    app.registration_method = value<std::string>(j, "registration_method", "GICP");
    app.ndt_resolution = value(j, "ndt_resolution", 1.5);
    app.ndt_step_size = value(j, "ndt_step_size", 0.1);
    app.gicp_max_correspondence_distance = value(j, "gicp_max_correspondence_distance", 30.0);
    app.gicp_transformation_epsilon = value(j, "gicp_transformation_epsilon", 1e-8);
    app.voxel_leaf_size = value(j, "voxel_leaf_size", 0.2);
    app.loop_search_query_stride = value(j, "loop_search_query_stride", 1);
    app.loop_edge_dedup_index_window = value(j, "loop_edge_dedup_index_window", 8);
    auto& search = app.loop_search;
    search.search_submap_num = value(j, "search_submap_num", 3);
    search.target_voxel_leaf_size = app.voxel_leaf_size;
    auto& aggregator = search.aggregator;
    aggregator.max_loop_candidate_count = value(j, "max_loop_candidate_count", 3);
    aggregator.distance_loop_closure = value(j, "distance_loop_closure", 30.0);
    aggregator.range_of_searching_loop_closure = value(j, "range_of_searching_loop_closure", 20.0);
    auto& gates = search.gates;
    gates.generic_score_threshold = value(j, "threshold_loop_closure_score", 1.5);
    gates.max_translation_m = value(j, "loop_max_translation_delta", 15.0);
    gates.max_rotation_deg = value(j, "loop_max_rotation_delta_deg", 45.0);
    gates.overlap_max_distance_m = 0.5;
    // Place recognition (off by default, as in the MID-360 profile): ScanContext searches every
    // earlier submap by its descriptor, wherever the odometry put it, and registers from the
    // descriptor's yaw; its own fitness and correction caps let a drifted revisit close.
    app.descriptors.use_scan_context = value(j, "use_scan_context", false);
    aggregator.scan_context_threshold = value(j, "scan_context_threshold", 0.3);
    aggregator.scan_context_query_stride = std::max(1, value(j, "scan_context_query_stride", 1));
    aggregator.scan_context_exclude_recent = std::max(1, value(j, "scan_context_exclude_recent", 50));
    gates.scan_context_score_threshold = value(j, "scan_context_loop_closure_score_threshold", -1.0);
    gates.max_translation_descriptor_m = value(j, "loop_max_translation_delta_descriptor", -1.0);
    gates.max_rotation_descriptor_deg = value(j, "loop_max_rotation_delta_deg_descriptor", -1.0);
    gates.min_overlap_ratio = value(j, "loop_min_overlap_ratio", 0.0);
    // The correction a loop may apply: at most offset + ratio x the travel between the two submaps,
    // the most an odometry can drift; a descriptor match that would need more is aliasing.
    gates.max_drift_ratio = value(j, "loop_max_drift_ratio", 0.0);
    gates.max_drift_offset_m = value(j, "loop_max_drift_offset", 0.5);
    search.prefer_scan_context_candidates = value(j, "prefer_scan_context_candidates", false);
    search.scan_context_yaw_for_distance_candidates = value(j, "scan_context_yaw_for_distance_candidates", false);
    adjacent.num_adjacent_pose_constraints = value(j, "num_adjacent_pose_constraints", 5);
    adjacent.info_weight = value(j, "adjacent_edge_info_weight", 1000.0);
    loop.info_weight = value(j, "loop_edge_info_weight", 100.0);
    loop.robust_kernel_type = value<std::string>(j, "loop_edge_robust_kernel_type", "huber");
    loop.robust_kernel_delta = value(j, "loop_edge_robust_kernel_delta", 1.0);
    iterations = value(j, "pose_graph_iterations", iterations);
    debug = value(j, "debug", false);
    aggregator.debug = debug;
  }
  bool debug = false;
};

void toPose7(const Eigen::Isometry3d& pose, double* out) {
  const Eigen::Vector3d t = pose.translation();
  const Eigen::Quaterniond q(pose.rotation());
  const double values[7] = {t.x(), t.y(), t.z(), q.x(), q.y(), q.z(), q.w()};
  for (int i = 0; i < 7; ++i) out[i] = values[i];
}

Eigen::Isometry3d fromPose7(const double* p) {
  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
  pose.linear() = Eigen::Quaterniond(p[6], p[3], p[4], p[5]).normalized().toRotationMatrix();
  pose.translation() = Eigen::Vector3d(p[0], p[1], p[2]);
  return pose;
}

class Backend {
public:
  explicit Backend(const nlohmann::json& params)
      : params_(params), app_(new graphslam::GraphSlamApplication(params_.app)) {}

  // Returns 0 (no submap), 1 (new submap) or 2 (new submap that added a loop edge; the pose graph
  // was optimized).
  int addFrame(double time_s, const double* pose7, int n, const float* world_xyz) {
    const Eigen::Isometry3d pose = fromPose7(pose7);
    const auto decision = graphslam::submap_creation::evaluate(
        pose.translation(), !submaps_.empty(), last_position_, params_.submap_distance_threshold);
    if (!decision.create) return 0;
    travel_ += decision.distance;
    last_position_ = pose.translation();

    // The scan in the body frame, voxel-filtered.
    Cloud::Ptr body(new Cloud);
    body->reserve(std::size_t(n));
    const Eigen::Isometry3f inverse = pose.inverse().cast<float>();
    for (int i = 0; i < n; ++i) {
      const Eigen::Vector3f p = inverse * Eigen::Vector3f(world_xyz[3 * i], world_xyz[3 * i + 1],
                                                          world_xyz[3 * i + 2]);
      pcl::PointXYZI point;
      point.x = p.x();
      point.y = p.y();
      point.z = p.z();
      point.intensity = 0.0f;
      body->push_back(point);
    }
    Cloud::Ptr stored(new Cloud);
    if (params_.submap_voxel_leaf_size > 0.0 && !body->empty()) {
      pcl::VoxelGrid<pcl::PointXYZI> voxel;
      const float leaf = float(params_.submap_voxel_leaf_size);
      voxel.setLeafSize(leaf, leaf, leaf);
      voxel.setInputCloud(body);
      voxel.filter(*stored);
    } else {
      stored = body;
    }

    // A new submap starts at its odometry pose moved by the latest correction.
    const Eigen::Isometry3d initial = correction() * pose;
    graphslam::backend_core::SubmapMeta meta;
    meta.pose = Eigen::Affine3d(pose.matrix());
    meta.travel_distance = travel_;
    meta.content_revision = graphslam::backend_core::targetCloudContentRevision(*stored);
    submaps_.push_back(meta);
    clouds_.push_back(stored);
    times_.push_back(time_s);
    optimized_.push_back(initial);

    const auto events = app_->processSubmaps(
        submaps_, [this](int index) { return clouds_[std::size_t(index)]; });
    bool changed = false;
    for (const auto& event : events) {
      changed = changed || event.graph_changed;
      if (event.search_output.proposal.found) {
        sources_[event.search_output.proposal.pair_id] = int(event.search_output.proposal.source);
      }
      if (params_.debug) {
        for (const auto& line : event.search_output.logs) std::cerr << line.text << "\n";
      }
    }
    // A new edge between places the user rejected leaves the graph as it was.
    if (!changed || !graphChanged()) return 1;
    optimize();
    return 2;
  }

  // The loop edges of the graph: the search's, less those the user rejected, then the user's.
  std::vector<GraphLoop> loops() const {
    std::vector<GraphLoop> out;
    for (const auto& edge : app_->stateSnapshot().loop_edges) {
      if (!rejected(edge.pair_id)) out.push_back({edge, false});
    }
    for (const auto& edge : manual_) out.push_back({edge, true});
    return out;
  }

  // Loop i's candidate source (loop_verifier::LoopCandidate::Source: 0 distance, 1 ScanContext, ...),
  // -1 for the user's.
  int loopSource(int i) const {
    const auto all = loops();
    if (i < 0 || i >= int(all.size()) || all[std::size_t(i)].manual) return -1;
    const auto it = sources_.find(all[std::size_t(i)].edge.pair_id);
    return it == sources_.end() ? 0 : it->second;
  }
  // How far loop i moves its two submaps from where the odometry has them, relative to each other:
  // the translation (m) and rotation (deg) of (odometry a^-1 b)^-1 x the loop's a^-1 b.
  std::pair<double, double> loopCorrection(int i) const {
    const auto all = loops();
    if (i < 0 || i >= int(all.size())) return {0.0, 0.0};
    const auto& edge = all[std::size_t(i)].edge;
    const Eigen::Isometry3d odom =
        odometryPose(std::size_t(edge.pair_id.first)).inverse() * odometryPose(std::size_t(edge.pair_id.second));
    const Eigen::Isometry3d delta = odom.inverse() * edge.relative_pose;
    return {delta.translation().norm(), Eigen::AngleAxisd(delta.rotation()).angle() * 180.0 / M_PI};
  }

  // Drops loop edge i (as loops() lists them) and optimizes again. A search edge stays rejected,
  // with any later one between the same places.
  bool rejectLoop(int i) {
    const auto all = loops();
    if (i < 0 || i >= int(all.size())) return false;
    if (all[std::size_t(i)].manual) {
      manual_.erase(manual_.begin() + (i - (int(all.size()) - int(manual_.size()))));
    } else {
      rejected_.push_back(all[std::size_t(i)].edge.pair_id);
    }
    graphChanged();
    optimize();
    return true;
  }

  // Registers submap b (with the submaps before it) to submap a (with its neighbours), both placed
  // by their current optimized poses, and adds the loop edge if the registration converged.
  // Returns 1 (added), 0 (did not converge) or -1 (not a valid pair).
  int addLoop(int a, int b) {
    if (a > b) std::swap(a, b);
    const int count = int(submaps_.size());
    if (a < 0 || b >= count || b - a <= params_.adjacent.num_adjacent_pose_constraints) return -1;
    const int span = std::max(1, params_.app.loop_search.search_submap_num);
    Cloud::Ptr source = aggregate(b - span + 1, b);
    Cloud::Ptr target = aggregate(a - span, a + span);
    if (source->empty() || target->empty()) return 0;
    auto registration = graphslam::backend_core::makeLoopRegistration(
        params_.app.registration_method, params_.app.ndt_resolution, 0,
        params_.app.gicp_max_correspondence_distance, params_.app.gicp_transformation_epsilon,
        params_.app.ndt_step_size);
    if (!registration) return -1;
    registration->setInputTarget(target);
    registration->setInputSource(source);
    Cloud aligned;
    registration->align(aligned, Eigen::Matrix4f::Identity());
    if (!registration->hasConverged()) return 0;
    const Eigen::Isometry3d correction(registration->getFinalTransformation().cast<double>());
    LoopEdge edge;
    edge.pair_id = {a, b};
    edge.relative_pose = optimized_[std::size_t(a)].inverse() * correction * optimized_[std::size_t(b)];
    edge.fitness_score = registration->getFitnessScore();
    manual_.push_back(edge);
    last_fitness_ = edge.fitness_score;
    last_correction_m_ = correction.translation().norm();
    graphChanged();
    optimize();
    return 1;
  }
  double lastFitness() const { return last_fitness_; }
  double lastCorrection() const { return last_correction_m_; }

  // The latest submap's optimized pose x its odometry pose^-1: maps odometry to the map frame.
  Eigen::Isometry3d correction() const {
    if (submaps_.empty()) return Eigen::Isometry3d::Identity();
    return optimized_.back() * Eigen::Isometry3d(submaps_.back().pose.matrix()).inverse();
  }

  std::size_t submapCount() const { return submaps_.size(); }
  Eigen::Isometry3d odometryPose(std::size_t i) const {
    return Eigen::Isometry3d(submaps_[i].pose.matrix());
  }
  const Eigen::Isometry3d& optimizedPose(std::size_t i) const { return optimized_[i]; }
  double time(std::size_t i) const { return times_[i]; }
  int optimizations() const { return optimizations_; }

private:
  // As GraphSlamApplication::optimize, with the graph's loop edges (loops()).
  void optimize() {
    std::vector<graphslam::pose_graph::SubmapNode> nodes(submaps_.size());
    for (std::size_t i = 0; i < submaps_.size(); ++i) {
      nodes[i].pose = Eigen::Isometry3d(submaps_[i].pose.matrix());
    }
    std::vector<graphslam::pose_graph::LoopConstraint> constraints;
    for (const auto& loop : loops()) {
      const auto& edge = loop.edge;
      if (edge.pair_id.first < 0 || edge.pair_id.second < 0 || edge.pair_id.first >= int(nodes.size()) ||
          edge.pair_id.second >= int(nodes.size())) {
        continue;
      }
      graphslam::pose_graph::LoopConstraint c;
      c.from = edge.pair_id.first;
      c.to = edge.pair_id.second;
      c.relative_pose = edge.relative_pose;
      c.fitness_score = edge.fitness_score;
      c.registration_information_valid = edge.registration_information_valid;
      c.registration_information = edge.registration_information;
      constraints.push_back(c);
    }
    const auto result = graphslam::pose_graph::optimizePoseGraph(
        nodes, constraints, {}, {}, params_.adjacent, params_.loop, graphslam::pose_graph::ImuEdgeConfig(),
        graphslam::pose_graph::Chi2Collection::NONE, true, params_.iterations);
    if (result.poses.size() == submaps_.size()) {
      optimized_ = result.poses;
      ++optimizations_;
    }
  }

  // Whether a rejected pair covers this one (both ends within the dedup window).
  bool rejected(const std::pair<int, int>& pair) const {
    const int window = params_.app.loop_edge_dedup_index_window;
    for (const auto& r : rejected_) {
      if (std::abs(pair.first - r.first) <= window && std::abs(pair.second - r.second) <= window) return true;
    }
    return false;
  }

  // Whether the graph's loop edges differ from those of the last call; remembers them.
  bool graphChanged() {
    std::vector<double> key;
    for (const auto& loop : loops()) {
      key.push_back(loop.edge.pair_id.first);
      key.push_back(loop.edge.pair_id.second);
      key.push_back(loop.edge.fitness_score);
      const Eigen::Matrix4d m = loop.edge.relative_pose.matrix();
      key.insert(key.end(), m.data(), m.data() + 16);
    }
    if (key == graph_key_) return false;
    graph_key_ = key;
    return true;
  }

  // Submaps first..last (clamped), each placed by its optimized pose, voxel-filtered as the loop
  // search filters its clouds.
  Cloud::Ptr aggregate(int first, int last) const {
    Cloud::Ptr all(new Cloud);
    for (int i = std::max(0, first); i <= std::min(last, int(submaps_.size()) - 1); ++i) {
      Cloud moved;
      pcl::transformPointCloud(*clouds_[std::size_t(i)], moved, optimized_[std::size_t(i)].matrix().cast<float>());
      *all += moved;
    }
    Cloud::Ptr out(new Cloud);
    if (all->empty()) return out;
    pcl::VoxelGrid<pcl::PointXYZI> voxel;
    const float leaf = float(params_.app.voxel_leaf_size);
    voxel.setLeafSize(leaf, leaf, leaf);
    voxel.setInputCloud(all);
    voxel.filter(*out);
    return out;
  }

  BackendParams params_;
  std::unique_ptr<graphslam::GraphSlamApplication> app_;
  std::vector<graphslam::backend_core::SubmapMeta> submaps_;
  std::vector<Cloud::Ptr> clouds_;
  std::vector<double> times_;
  std::vector<Eigen::Isometry3d> optimized_;
  Eigen::Vector3d last_position_ = Eigen::Vector3d::Zero();
  double travel_ = 0.0;
  int optimizations_ = 0;
  std::vector<std::pair<int, int>> rejected_;
  std::vector<LoopEdge> manual_;
  std::map<std::pair<int, int>, int> sources_;  // the candidate source of each search edge
  std::vector<double> graph_key_;
  double last_fitness_ = 0.0;
  double last_correction_m_ = 0.0;
};

std::unique_ptr<Backend> g_backend;
double g_pose_buffer[7];
int g_pair_buffer[2];
std::string g_text;

}  // namespace

API int backend_create(const char* params_json) {
  try {
    g_backend.reset(new Backend(nlohmann::json::parse(params_json)));
    return 1;
  } catch (const std::exception& e) {
    std::cerr << "backend_create: " << e.what() << "\n";
    return 0;
  }
}
API int backend_add_frame(double time_s, const double* pose7, int n, const float* world_xyz) {
  try {
    return g_backend->addFrame(time_s, pose7, n, world_xyz);
  } catch (const std::exception& e) {
    std::cerr << "backend_add_frame: " << e.what() << "\n";
    return -1;
  }
}
API int backend_submap_count() { return int(g_backend->submapCount()); }
API const double* backend_submap_odometry_pose(int i) {
  toPose7(g_backend->odometryPose(std::size_t(i)), g_pose_buffer);
  return g_pose_buffer;
}
API const double* backend_submap_optimized_pose(int i) {
  toPose7(g_backend->optimizedPose(std::size_t(i)), g_pose_buffer);
  return g_pose_buffer;
}
API const double* backend_correction() {
  toPose7(g_backend->correction(), g_pose_buffer);
  return g_pose_buffer;
}
// The graph's loop edges: the search's (less those rejected), then those the user added.
API int backend_loop_count() { return int(g_backend->loops().size()); }
API const int* backend_loop_pair(int i) {
  const auto loops = g_backend->loops();
  g_pair_buffer[0] = loops[std::size_t(i)].edge.pair_id.first;
  g_pair_buffer[1] = loops[std::size_t(i)].edge.pair_id.second;
  return g_pair_buffer;
}
API double backend_loop_fitness(int i) { return g_backend->loops()[std::size_t(i)].edge.fitness_score; }
// Loop i's candidate source (Backend::loopSource).
API int backend_loop_source(int i) { return g_backend->loopSource(i); }
// Loop i's correction: [translation m, rotation deg] in the shared pose buffer.
API double* backend_loop_correction(int i) {
  const auto c = g_backend->loopCorrection(i);
  g_pose_buffer[0] = c.first;
  g_pose_buffer[1] = c.second;
  return g_pose_buffer;
}
API int backend_loop_manual(int i) { return g_backend->loops()[std::size_t(i)].manual ? 1 : 0; }
// Drops loop edge i and optimizes again: 1, or 0 for no such edge.
API int backend_reject_loop(int i) {
  try {
    return g_backend->rejectLoop(i) ? 1 : 0;
  } catch (const std::exception& e) {
    std::cerr << "backend_reject_loop: " << e.what() << "\n";
    return -2;
  }
}
// Registers submaps a and b and adds the loop edge: 1 (added), 0 (did not converge), -1 (not a
// valid pair: an end out of range, or the two within num_adjacent_pose_constraints), -2 (error).
// backend_last_registration then gives { fitness, correction (m) } of the added edge.
API int backend_add_loop(int a, int b) {
  try {
    return g_backend->addLoop(a, b);
  } catch (const std::exception& e) {
    std::cerr << "backend_add_loop: " << e.what() << "\n";
    return -2;
  }
}
API const double* backend_last_registration() {
  g_pose_buffer[0] = g_backend->lastFitness();
  g_pose_buffer[1] = g_backend->lastCorrection();
  return g_pose_buffer;
}
API int backend_optimization_count() { return g_backend->optimizations(); }
// The optimized submap poses as TUM lines (time x y z qx qy qz qw).
API const char* backend_trajectory_tum() {
  std::ostringstream out;
  char line[256];
  for (std::size_t i = 0; i < g_backend->submapCount(); ++i) {
    double p[7];
    toPose7(g_backend->optimizedPose(i), p);
    std::snprintf(line, sizeof(line), "%.9f %.9f %.9f %.9f %.9f %.9f %.9f %.9f\n",
                  g_backend->time(i), p[0], p[1], p[2], p[3], p[4], p[5], p[6]);
    out << line;
  }
  g_text = out.str();
  return g_text.c_str();
}
