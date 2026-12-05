#include "maze_perception_cpp/config.hpp"

#include <cmath>
#include <sstream>
#include <stdexcept>
#include <vector>

#include <yaml-cpp/yaml.h>

namespace maze_perception_cpp {

cv::Matx<double, 4, 3> BoardModel::marker_corners(int id) const {
  const cv::Vec3d& c = markers.at(id);
  const double h = marker_size / 2.0;
  return {c[0] - h, c[1] + h, c[2],
          c[0] + h, c[1] + h, c[2],
          c[0] + h, c[1] - h, c[2],
          c[0] - h, c[1] - h, c[2]};
}

cv::Size RectifiedSettings::size() const {
  return {static_cast<int>(std::lround((x_range[1] - x_range[0]) * px_per_m)),
          static_cast<int>(std::lround((y_range[1] - y_range[0]) * px_per_m))};
}

namespace {

[[noreturn]] void fail(const std::string& what) { throw std::invalid_argument(what); }

// node[key], or "<path>: missing key 'key'"
YAML::Node field(const YAML::Node& node, const std::string& key, const std::string& path) {
  YAML::Node v = node.IsMap() ? node[key] : YAML::Node();
  if (!v) fail(path + ": missing key '" + key + "'");
  return v;
}

template <typename T>
T scalar(const YAML::Node& node, const std::string& key) {
  try {
    return node.as<T>();
  } catch (const YAML::Exception&) {
    fail(key + " has a bad value");
  }
}

std::vector<double> numbers(const YAML::Node& node, const std::string& key) {
  if (!node.IsSequence()) fail(key + " must be a list of numbers");
  std::vector<double> v;
  for (const auto& x : node) v.push_back(scalar<double>(x, key));
  return v;
}

std::string list_str(const std::vector<double>& v) {
  std::ostringstream s;
  s << '[';
  for (size_t i = 0; i < v.size(); ++i) s << (i ? ", " : "") << v[i];
  s << ']';
  return s.str();
}

// [min, max] with min < max
cv::Vec2d pair(const std::vector<double>& v, const std::string& key) {
  if (v.size() != 2 || !(v[0] < v[1])) {
    fail(key + " must be [min, max] with min < max, got " + list_str(v));
  }
  return {v[0], v[1]};
}

}  // namespace

PerceptionConfig load_perception_config(const std::string& path) {
  YAML::Node raw;
  try {
    raw = YAML::LoadFile(path);
  } catch (const YAML::Exception& e) {
    fail(path + ": cannot read: " + e.what());
  }

  PerceptionConfig cfg;
  const YAML::Node a = field(raw, "aruco", path);
  const YAML::Node p = field(raw, "pose", path);
  const YAML::Node r = field(raw, "rectified", path);

  const YAML::Node markers = field(a, "markers", path);
  if (!markers.IsMap()) fail("aruco.markers must be a map of id to [x, y, z]");
  std::map<int, std::vector<double>> centers;
  for (const auto& kv : markers) {
    centers[scalar<int>(kv.first, "aruco.markers")] = numbers(kv.second, "aruco.markers");
  }
  cfg.board.dictionary = scalar<std::string>(field(a, "dictionary", path), "aruco.dictionary");
  cfg.board.marker_size = scalar<double>(field(a, "marker_size", path), "aruco.marker_size");

  cfg.pose.min_markers = scalar<int>(field(p, "min_markers", path), "pose.min_markers");
  cfg.pose.max_reprojection_px =
      scalar<double>(field(p, "max_reprojection_px", path), "pose.max_reprojection_px");

  cfg.rectified.x_range = pair(numbers(field(r, "x_range", path), "rectified.x_range"), "rectified.x_range");
  cfg.rectified.y_range = pair(numbers(field(r, "y_range", path), "rectified.y_range"), "rectified.y_range");
  cfg.rectified.px_per_m = scalar<double>(field(r, "px_per_m", path), "rectified.px_per_m");

  const YAML::Node b = field(raw, "ball", path);
  const std::vector<double> floor = numbers(field(b, "floor", path), "ball.floor");
  if (floor.size() != 4) fail("ball.floor must be [x_min, x_max, y_min, y_max]");
  const cv::Vec2d fx = pair({floor[0], floor[1]}, "ball.floor x");
  const cv::Vec2d fy = pair({floor[2], floor[3]}, "ball.floor y");
  cfg.ball.floor = {fx[0], fx[1], fy[0], fy[1]};
  cfg.ball.radius = scalar<double>(field(b, "radius", path), "ball.radius");
  cfg.ball.wall_height = scalar<double>(field(b, "wall_height", path), "ball.wall_height");
  cfg.ball.not_floor = scalar<double>(field(b, "not_floor", path), "ball.not_floor");
  cfg.ball.min_score = scalar<double>(field(b, "min_score", path), "ball.min_score");

  const YAML::Node k = field(raw, "tracking", path);
  TrackingSettings& t = cfg.tracking;
  t.accel_noise = scalar<double>(field(k, "accel_noise", path), "tracking.accel_noise");
  t.measurement_noise = scalar<double>(field(k, "measurement_noise", path), "tracking.measurement_noise");
  t.initial_speed = scalar<double>(field(k, "initial_speed", path), "tracking.initial_speed");
  t.max_jump = scalar<double>(field(k, "max_jump", path), "tracking.max_jump");
  t.max_rejects = scalar<int>(field(k, "max_rejects", path), "tracking.max_rejects");
  t.lost_reset = scalar<double>(field(k, "lost_reset", path), "tracking.lost_reset");

  for (const auto& [id, c] : centers) {
    if (c.size() != 3) fail("aruco.markers: each center must be [x, y, z]");
    cfg.board.markers[id] = {c[0], c[1], c[2]};
  }
  if (cfg.board.marker_size <= 0) fail("aruco.marker_size must be positive");
  if (cfg.pose.min_markers < 1 || cfg.pose.min_markers > static_cast<int>(cfg.board.markers.size())) {
    fail("pose.min_markers must be between 1 and " + std::to_string(cfg.board.markers.size()));
  }
  if (cfg.rectified.px_per_m <= 0) fail("rectified.px_per_m must be positive");
  const BallSettings& ball = cfg.ball;
  if (ball.radius <= 0 || ball.not_floor <= 0 || ball.wall_height <= 0) {
    fail("ball.radius, ball.wall_height and ball.not_floor must be positive");
  }
  if (!(ball.min_score > 0 && ball.min_score < 1)) fail("ball.min_score must be between 0 and 1");
  const double radius_px = ball.radius * cfg.rectified.px_per_m;
  if (radius_px < 3) {
    std::ostringstream s;
    s << "ball.radius is " << std::fixed;
    s.precision(1);
    s << radius_px << " px in the rectified image; raise rectified.px_per_m so that it is at least 3 px";
    fail(s.str());
  }
  const cv::Vec4d& f = ball.floor;
  if (f[0] < cfg.rectified.x_range[0] || f[1] > cfg.rectified.x_range[1] ||
      f[2] < cfg.rectified.y_range[0] || f[3] > cfg.rectified.y_range[1]) {
    fail("ball.floor must lie inside the rectified area");
  }
  if (std::min(f[1] - f[0], f[3] - f[2]) <= 2 * ball.radius) fail("ball.floor is too small for the ball");
  const std::vector<std::pair<const char*, double>> positive = {
      {"accel_noise", t.accel_noise}, {"measurement_noise", t.measurement_noise},
      {"initial_speed", t.initial_speed}, {"max_jump", t.max_jump}, {"lost_reset", t.lost_reset}};
  for (const auto& [name, value] : positive) {
    if (value <= 0) fail(std::string("tracking.") + name + " must be positive");
  }
  if (t.max_rejects < 1) fail("tracking.max_rejects must be at least 1");
  return cfg;
}

}  // namespace maze_perception_cpp
