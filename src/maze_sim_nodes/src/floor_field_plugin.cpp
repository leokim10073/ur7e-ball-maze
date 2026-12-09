// The real board's floor as an extra force on the ball: slopes that change from spot to spot, a
// Coulomb-like rolling loss and stiction (sim.yaml `floor`). The model, the numbers and the force
// law are in maze_sim_description/floor_field.py; floor_force there mirrors pre_step here. The
// numbers come from the model's <numeric> "floor_field", written by the scene builder.

#include <cmath>
#include <vector>

#include <mujoco/mujoco.h>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/rclcpp.hpp>

#include "mujoco_ros2_control_plugins/mujoco_ros2_control_plugins_base.hpp"

namespace maze_sim_nodes
{

class FloorFieldPlugin : public mujoco_ros2_control_plugins::MuJoCoROS2ControlPluginBase
{
public:
  bool init(rclcpp::Node::SharedPtr node, const mjModel * model, mjData * /*data*/) override
  {
    auto log = node->get_logger();
    model_ = model;
    ball_ = mj_name2id(model, mjOBJ_BODY, "ball");
    board_ = mj_name2id(model, mjOBJ_BODY, "board");
    ball_geom_ = mj_name2id(model, mjOBJ_GEOM, "ball");
    const int num = mj_name2id(model, mjOBJ_NUMERIC, "floor_field");
    if (ball_ < 0 || board_ < 0 || ball_geom_ < 0 || num < 0 || model->numeric_size[num] < kHeader) {
      RCLCPP_ERROR(log, "FloorFieldPlugin: the model has no ball, board or floor_field numeric");
      return false;
    }
    const mjtNum * p = model->numeric_data + model->numeric_adr[num];
    loss_ = p[0];
    stick_accel_ = p[1];
    stick_speed_ = p[2];
    bias_[0] = p[3];
    bias_[1] = p[4];
    const int waves = static_cast<int>(p[5]);
    if (model->numeric_size[num] != kHeader + 4 * waves) {
      RCLCPP_ERROR(log, "FloorFieldPlugin: floor_field has %d values, expected %d", model->numeric_size[num],
                   kHeader + 4 * waves);
      return false;
    }
    waves_.assign(p + kHeader, p + kHeader + 4 * waves);
    RCLCPP_INFO(log, "FloorFieldPlugin: %d waves, loss %.3f m/s^2, stiction %.2f m/s^2 below %.1f mm/s", waves,
                loss_ / 1.4, stick_accel_, stick_speed_ * 1000);
    return true;
  }

  // physics thread, before every step: xfrc_applied keeps its value, so every step writes it
  void pre_step(mjData * d) override
  {
    mjtNum * f = d->xfrc_applied + 6 * ball_;
    mju_zero(f, 6);
    const mjtNum * R = d->xmat + 9 * board_;  // board axes in world, row-major
    mjtNum dp[3], p[3];
    mju_sub3(dp, d->xpos + 3 * ball_, d->xpos + 3 * board_);
    mju_mulMatTVec3(p, R, dp);  // ball in the board frame
    const bool fresh = have_last_;
    mjtNum v[2] = {0, 0};
    if (fresh) {
      v[0] = (p[0] - last_[0]) / model_->opt.timestep;
      v[1] = (p[1] - last_[1]) / model_->opt.timestep;
    }
    last_[0] = p[0];
    last_[1] = p[1];
    have_last_ = true;
    if (!fresh || !on_floor(d, R)) {
      return;
    }
    mjtNum g_board[3];
    mju_mulMatTVec3(g_board, R, model_->opt.gravity);
    const mjtNum a[2] = {force_x(p, g_board, v, 0), force_x(p, g_board, v, 1)};
    const mjtNum m = model_->body_subtreemass[ball_];
    for (int i = 0; i < 3; ++i) {  // world = R [a 0] m
      f[i] = m * (R[3 * i] * a[0] + R[3 * i + 1] * a[1]);
    }
  }

  void on_reset(mjData * d) override
  {
    mju_zero(d->xfrc_applied + 6 * ball_, 6);
    have_last_ = false;
  }

  void cleanup() override
  {
  }

private:
  static constexpr int kHeader = 6;
  static constexpr mjtNum kG = 9.81;
  static constexpr mjtNum kVSmooth = 0.002;  // floor_field.V_SMOOTH

  // a contact between the ball and the board whose normal is along the board's z: the floor, not a wall
  bool on_floor(const mjData * d, const mjtNum * R) const
  {
    for (int i = 0; i < d->ncon; ++i) {
      const mjContact & c = d->contact[i];
      int other = -1;
      if (c.geom1 == ball_geom_) {
        other = c.geom2;
      } else if (c.geom2 == ball_geom_) {
        other = c.geom1;
      }
      if (other < 0 || model_->geom_bodyid[other] != board_) {
        continue;
      }
      const mjtNum nz = c.frame[0] * R[2] + c.frame[1] * R[5] + c.frame[2] * R[8];  // normal . board z
      if (std::fabs(nz) > 0.9) {
        return true;
      }
    }
    return false;
  }

  // floor_field.floor_force, one axis at a time (the branch is the same for both)
  mjtNum force_x(const mjtNum * p, const mjtNum * g_board, const mjtNum * v, int axis) const
  {
    mjtNum slope[2] = {bias_[0], bias_[1]};
    for (size_t w = 0; w + 3 < waves_.size(); w += 4) {
      const mjtNum s = waves_[w + 2] * std::sin(waves_[w] * p[0] + waves_[w + 1] * p[1] + waves_[w + 3]);
      slope[0] += kG * s * waves_[w];
      slope[1] += kG * s * waves_[w + 1];
    }
    const mjtNum drive[2] = {g_board[0] + slope[0], g_board[1] + slope[1]};
    const mjtNum speed = std::hypot(v[0], v[1]);
    if (speed < stick_speed_ && std::hypot(drive[0], drive[1]) < stick_accel_) {
      return -g_board[axis];
    }
    if (speed <= 0) {
      return slope[axis];
    }
    return slope[axis] - loss_ * std::fmin(1.0, speed / kVSmooth) * v[axis] / speed;
  }

  const mjModel * model_ = nullptr;
  int ball_ = -1, board_ = -1, ball_geom_ = -1;
  mjtNum loss_ = 0, stick_accel_ = 0, stick_speed_ = 0;
  mjtNum bias_[2] = {0, 0};
  std::vector<mjtNum> waves_;
  mjtNum last_[2] = {0, 0};
  bool have_last_ = false;
};

}  // namespace maze_sim_nodes

PLUGINLIB_EXPORT_CLASS(maze_sim_nodes::FloorFieldPlugin, mujoco_ros2_control_plugins::MuJoCoROS2ControlPluginBase)
