#include "maze_arm_control/joint_estimator.hpp"

#include <cmath>

namespace maze_arm_control
{

void JointEstimator::reset(const Joints & q)
{
  value_ = q;
  last_qd_.reset();
  started_ = true;
}

const Joints & JointEstimator::update(const Joints & q, const std::optional<Joints> & qd, double dt)
{
  if (!started_ || !qd || !(tau_ > 0.0) || !(dt > 0.0)) {
    reset(q);
    last_qd_ = qd;
    return value_;
  }
  value_ += 0.5 * (last_qd_.value_or(*qd) + *qd) * dt;
  value_ += (1.0 - std::exp(-dt / tau_)) * (q - value_);
  last_qd_ = qd;
  return value_;
}

}  // namespace maze_arm_control
