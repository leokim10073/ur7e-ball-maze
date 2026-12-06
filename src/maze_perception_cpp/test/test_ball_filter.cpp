#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdio>

#include "golden.hpp"
#include "maze_perception_cpp/ball_filter.hpp"
#include "maze_perception_cpp/config.hpp"

using namespace maze_perception_cpp;

TEST(BallFilter, MatchesPythonSequence) {
  const TrackingSettings settings = load_perception_config(MAZE_PERCEPTION_CONFIG).tracking;
  const FilterSequence seq = load_filter_sequence();
  BallFilter filter(settings);

  double worst = 0;
  int returned_count = 0;
  for (size_t i = 0; i < seq.t.size(); ++i) {
    SCOPED_TRACE("step " + std::to_string(i));
    std::optional<cv::Vec2d> z;
    if (!std::isnan(seq.meas[i][0])) z = seq.meas[i];
    const std::optional<BallEstimate> out = filter.step(seq.t[i], z);
    ASSERT_EQ(out.has_value(), seq.returned[i] != 0);
    if (!out) continue;
    ++returned_count;
    const auto& e = seq.est[i];
    EXPECT_EQ(out->tracking_ok, e[8] != 0.0);
    EXPECT_DOUBLE_EQ(out->stamp, seq.t[i]);
    const double got[8] = {out->x,  out->y,  out->vx,  out->vy,
                           out->position_covariance[0], out->position_covariance[1],
                           out->position_covariance[2], out->position_covariance[3]};
    for (int j = 0; j < 8; ++j) {
      const double tol = std::max(1e-12, 1e-9 * std::abs(e[j]));
      EXPECT_NEAR(got[j], e[j], tol) << "component " << j;
      if (e[j] != 0.0) worst = std::max(worst, std::abs(got[j] - e[j]) / std::abs(e[j]));
    }
  }
  EXPECT_GT(returned_count, 100);
  std::printf("largest relative error: %.3e\n", worst);
}
