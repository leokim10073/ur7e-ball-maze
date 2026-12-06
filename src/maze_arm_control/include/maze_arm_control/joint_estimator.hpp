// The joint positions the controller's feedback uses: a complementary filter of the measured positions
// and velocities. Each step the estimate moves by the measured velocity (trapezoid over dt), then is
// pulled toward the measured position with time constant tau. On the UR7e (2026-12-06) joint_states
// sometimes carried a position one cycle early or late (0.25-0.4 mrad off at 0.2 rad/s, back the next
// sample) while its velocity was right; k = 20 turned each into a one-step 8 mrad/s command spike that
// the joints heard. The velocity carries no such slip, and the pull keeps the estimate on the
// positions over time (no drift, no lag at the loop's 3 Hz).
#pragma once

#include <optional>

#include "maze_arm_control/kinematics.hpp"

namespace maze_arm_control
{

class JointEstimator
{
public:
  explicit JointEstimator(double tau) : tau_(tau) {}

  // Start at the measured positions (and forget the last velocity).
  void reset(const Joints & q);
  // A joint state dt after the last one. Without a velocity, tau 0, no start yet or dt not > 0, the
  // estimate is the measured position.
  const Joints & update(const Joints & q, const std::optional<Joints> & qd, double dt);

  const Joints & value() const {return value_;}

private:
  double tau_;
  bool started_ = false;
  Joints value_ = Joints::Zero();
  std::optional<Joints> last_qd_;
};

}  // namespace maze_arm_control
