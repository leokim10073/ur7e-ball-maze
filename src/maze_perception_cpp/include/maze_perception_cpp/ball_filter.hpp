#pragma once
// The ball's state from the per-frame measurements: a constant-velocity Kalman filter in the board
// frame, run at each image's capture time. Port of maze_perception/ball_filter.py.
//
// State [x, y, vx, vy] (m, m/s), white acceleration noise between frames. A measurement farther
// from the prediction than max_jump + 3 sigma is gated out; after max_rejects in a row the filter
// restarts from the measurement. Without a measurement the state is the prediction and tracking is
// not ok; after lost_reset seconds without one the ball is forgotten. A stamp not newer than the
// last one is ignored.

#include <array>
#include <optional>

#include <Eigen/Dense>
#include <opencv2/core.hpp>

#include "maze_perception_cpp/config.hpp"

namespace maze_perception_cpp {

/// One contract-2 message without ROS types.
struct BallEstimate {
  double stamp = 0;  // s, capture time of the image
  double x = 0, y = 0;    // m, board frame
  double vx = 0, vy = 0;  // m/s
  std::array<double, 4> position_covariance{};  // 2x2 row-major, m^2; zeros if unknown
  bool tracking_ok = false;                     // this frame's measurement was used
};

class BallFilter {
 public:
  explicit BallFilter(const TrackingSettings& settings);

  /// Advance to capture time t (s) with this frame's ball center (board x, y in m), or none when it
  /// was not found. Nothing (and no change) for a frame not newer than the last.
  std::optional<BallEstimate> step(double t, std::optional<cv::Vec2d> measurement);

  /// Forget the ball. The time of the last frame is kept, as in Python.
  void reset();

  bool initialized() const { return initialized_; }

 private:
  void start(double t, const Eigen::Vector2d& z);
  void predict(double dt);
  BallEstimate estimate(bool tracking_ok) const;

  TrackingSettings s_;
  bool initialized_ = false;
  Eigen::Vector4d state_ = Eigen::Vector4d::Zero();  // x, y, vx, vy
  Eigen::Matrix4d P_ = Eigen::Matrix4d::Zero();
  std::optional<double> t_;          // time of the state
  std::optional<double> last_seen_;  // time of the last measurement used
  int rejects_ = 0;                  // gated measurements in a row
};

}  // namespace maze_perception_cpp
