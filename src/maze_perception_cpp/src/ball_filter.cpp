#include "maze_perception_cpp/ball_filter.hpp"

#include <cmath>

namespace maze_perception_cpp {

BallFilter::BallFilter(const TrackingSettings& settings) : s_(settings) {}

void BallFilter::reset() {
  initialized_ = false;
  state_.setZero();
  P_.setZero();
  last_seen_.reset();
  rejects_ = 0;
}

void BallFilter::start(double t, const Eigen::Vector2d& z) {
  const double r2 = s_.measurement_noise * s_.measurement_noise;
  const double v2 = s_.initial_speed * s_.initial_speed;
  state_ << z[0], z[1], 0.0, 0.0;
  P_ = Eigen::Vector4d(r2, r2, v2, v2).asDiagonal();
  initialized_ = true;
  last_seen_ = t;
  rejects_ = 0;
}

void BallFilter::predict(double dt) {
  Eigen::Matrix4d F = Eigen::Matrix4d::Identity();
  F(0, 2) = F(1, 3) = dt;
  const double q = s_.accel_noise * s_.accel_noise;
  // white acceleration: position and velocity noise of a random constant push over dt
  const double q_pp = q * dt * dt * dt * dt / 4, q_pv = q * dt * dt * dt / 2, q_vv = q * dt * dt;
  Eigen::Matrix4d Q = Eigen::Matrix4d::Zero();
  Q(0, 0) = Q(1, 1) = q_pp;
  Q(0, 2) = Q(2, 0) = Q(1, 3) = Q(3, 1) = q_pv;
  Q(2, 2) = Q(3, 3) = q_vv;
  state_ = F * state_;
  P_ = F * P_ * F.transpose() + Q;
}

std::optional<BallEstimate> BallFilter::step(double t, std::optional<cv::Vec2d> measurement) {
  if (t_ && t <= *t_) return std::nullopt;
  const double dt = t_ ? t - *t_ : 0.0;
  const bool had_time = t_.has_value();
  t_ = t;
  if (initialized_) {
    if (had_time) predict(dt);
    if (last_seen_ && t - *last_seen_ > s_.lost_reset && !measurement) reset();
  }

  bool used = false;
  if (measurement) {
    const Eigen::Vector2d z((*measurement)[0], (*measurement)[1]);
    if (!initialized_) {
      start(t, z);
      used = true;
    } else {
      Eigen::Matrix<double, 2, 4> H = Eigen::Matrix<double, 2, 4>::Zero();
      H(0, 0) = H(1, 1) = 1.0;
      const Eigen::Matrix2d R = Eigen::Matrix2d::Identity() * (s_.measurement_noise * s_.measurement_noise);
      const Eigen::Matrix2d S = H * P_ * H.transpose() + R;
      const Eigen::Vector2d innov = z - H * state_;
      if (innov.norm() <= s_.max_jump + 3 * std::sqrt(S.trace() / 2)) {
        const Eigen::Matrix<double, 4, 2> K = P_ * H.transpose() * S.inverse();
        state_ = state_ + K * innov;
        const Eigen::Matrix4d I_KH = Eigen::Matrix4d::Identity() - K * H;
        // Joseph form: stays symmetric and positive
        P_ = I_KH * P_ * I_KH.transpose() + K * R * K.transpose();
        last_seen_ = t;
        rejects_ = 0;
        used = true;
      } else {
        ++rejects_;
        if (rejects_ >= s_.max_rejects) {
          start(t, z);
          used = true;
        }
      }
    }
  }
  return estimate(used);
}

BallEstimate BallFilter::estimate(bool tracking_ok) const {
  BallEstimate e;
  e.stamp = t_ ? *t_ : 0.0;
  if (!initialized_) return e;
  e.x = state_[0];
  e.y = state_[1];
  e.vx = state_[2];
  e.vy = state_[3];
  e.position_covariance = {P_(0, 0), P_(0, 1), P_(1, 0), P_(1, 1)};
  e.tracking_ok = tracking_ok;
  return e;
}

}  // namespace maze_perception_cpp
