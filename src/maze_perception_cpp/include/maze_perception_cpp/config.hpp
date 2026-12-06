#pragma once
// perception.yaml: the ArUco board model, the pose and rectification settings, the ball, and its
// tracking filter. Port of maze_perception/config.py.

#include <map>
#include <string>

#include <opencv2/core.hpp>

namespace maze_perception_cpp {

/// Where the ArUco markers sit on the board, in the board frame (m).
struct BoardModel {
  std::string dictionary;
  double marker_size = 0;
  std::map<int, cv::Vec3d> markers;  // id -> marker center

  /// Corners of one marker in OpenCV's order (top-left, top-right, bottom-right, bottom-left of
  /// the marker image), with the image's top edge toward board +y; one corner per row.
  cv::Matx<double, 4, 3> marker_corners(int id) const;
};

struct PoseSettings {
  int min_markers = 0;
  double max_reprojection_px = 0;
};

/// Board area drawn in the rectified (top-down) image and its scale.
struct RectifiedSettings {
  cv::Vec2d x_range, y_range;
  double px_per_m = 0;

  cv::Size size() const;  // width, height in pixels
};

struct BallSettings {
  double radius = 0;                 // m
  cv::Vec4d floor;                   // x_min, x_max, y_min, y_max inside the outer walls, m
  double wall_height = 0;            // m above the floor
  double not_floor = 0;              // CIELAB distance at which a pixel is fully not floor
  double min_score = 0;              // 0..1
};

struct TrackingSettings {
  double accel_noise = 0;        // m/s^2, white acceleration of the constant-velocity model
  double measurement_noise = 0;  // m, per axis
  double initial_speed = 0;      // m/s, velocity standard deviation of a new track
  double max_jump = 0;           // m, beyond the prediction (+ 3 sigma) a measurement is a misdetection
  int max_rejects = 0;           // misdetections in a row after which the filter restarts
  double lost_reset = 0;         // s without a measurement after which the ball is forgotten
};

struct PerceptionConfig {
  BoardModel board;
  PoseSettings pose;
  RectifiedSettings rectified;
  BallSettings ball;
  TrackingSettings tracking;
};

/// Read and check perception.yaml; a bad value throws std::invalid_argument naming its key.
PerceptionConfig load_perception_config(const std::string& path);

}  // namespace maze_perception_cpp
