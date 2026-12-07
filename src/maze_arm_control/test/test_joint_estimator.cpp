// The complementary filter on the joint positions the feedback uses.
#include <gtest/gtest.h>

#include <cmath>

#include "maze_arm_control/joint_estimator.hpp"

using maze_arm_control::JointEstimator;
using maze_arm_control::Joints;

namespace
{
constexpr double kDt = 0.002;
}

TEST(JointEstimator, IgnoresAPositionOneCycleOff)
{
  // As on the UR7e: 0.2 rad/s, one joint state whose position is a cycle late (0.4 mrad behind) while
  // its velocity is right. The raw position would put a 0.4 mrad step into k * error (8 mrad/s at k = 20).
  JointEstimator est(0.02);
  const double v = 0.2;
  Joints qd = Joints::Constant(v);
  est.reset(Joints::Zero());
  double worst = 0.0;
  for (int k = 1; k < 500; ++k) {
    Joints q = Joints::Constant(v * k * kDt);
    if (k == 250) {q = Joints::Constant(v * (k - 1) * kDt);}
    est.update(q, qd, kDt);
    worst = std::max(worst, std::abs(est.value()[0] - v * k * kDt));
  }
  EXPECT_LT(worst, 0.04e-3);  // a tenth of the slip
}

TEST(JointEstimator, FollowsThePositionsWithoutLagOrDrift)
{
  // A 1 Hz sine with a velocity 2% too high: the estimate stays on the positions.
  JointEstimator est(0.02);
  est.reset(Joints::Zero());
  double worst = 0.0;
  for (int k = 1; k < 2000; ++k) {
    const double t = k * kDt, w = 2.0 * M_PI;
    const Joints q = Joints::Constant(0.05 * std::sin(w * t));
    const Joints qd = Joints::Constant(1.02 * 0.05 * w * std::cos(w * t));
    est.update(q, qd, kDt);
    if (k > 100) {worst = std::max(worst, (est.value() - q).cwiseAbs().maxCoeff());}
  }
  EXPECT_LT(worst, 1.5e-4);  // 2% of 0.31 rad/s times tau: 0.13 mrad at most, then back as the speed changes
}

TEST(JointEstimator, MeasuredPositionWithoutVelocityOrTau)
{
  const Joints q = Joints::Constant(0.3);
  JointEstimator est(0.02);
  est.reset(Joints::Zero());
  EXPECT_EQ(est.update(q, std::nullopt, kDt), q);   // no velocity in the joint state
  JointEstimator off(0.0);
  off.reset(Joints::Zero());
  EXPECT_EQ(off.update(q, Joints::Constant(1.0), kDt), q);  // tau 0: off
  JointEstimator fresh(0.02);
  EXPECT_EQ(fresh.update(q, Joints::Constant(1.0), kDt), q);  // the first state
  EXPECT_EQ(est.update(Joints::Constant(0.1), Joints::Zero(), 0.0), Joints::Constant(0.1));  // dt 0
}
