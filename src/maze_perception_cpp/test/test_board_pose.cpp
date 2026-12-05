#include <gtest/gtest.h>

#include <cmath>

#include "golden.hpp"

using namespace maze_perception_cpp;

TEST(Golden, LoadsEveryCase) {
  for (const char* name : {"level", "tilted", "wall_corner", "distorted", "no_ball", "two_markers"}) {
    SCOPED_TRACE(name);
    GoldenCase c = load_case(name);
    EXPECT_EQ(c.image_bgr.cols, 1280);
    EXPECT_EQ(c.image_bgr.rows, 720);
    EXPECT_EQ(c.image_bgr.type(), CV_8UC3);
    EXPECT_EQ(c.width, 1280);
    EXPECT_EQ(c.height, 720);
    EXPECT_GT(c.K.at<double>(0, 0), 0.0);
    if (c.pose_found) {
      EXPECT_EQ(c.corners.size(), 4u);
      EXPECT_EQ(c.rect.size(), c.coverage.size());
      EXPECT_EQ(c.rect.size(), c.wall_mask.size());
      EXPECT_EQ(c.walls.rows, 60);
    } else {
      EXPECT_LT(c.corners.size(), 3u);
    }
  }
}

TEST(Golden, BallAndPoseFlags) {
  EXPECT_TRUE(load_case("level").ball.has_value());
  EXPECT_TRUE(load_case("wall_corner").ball_found);
  GoldenCase none = load_case("no_ball");
  EXPECT_TRUE(none.pose_found);
  EXPECT_FALSE(none.ball_found);
  EXPECT_FALSE(none.ball.has_value());
  EXPECT_FALSE(load_case("two_markers").pose_found);
}

TEST(Golden, LoadsTheFilterSequence) {
  FilterSequence s = load_filter_sequence();
  ASSERT_GT(s.t.size(), 100u);
  EXPECT_EQ(s.meas.size(), s.t.size());
  EXPECT_EQ(s.returned.size(), s.t.size());
  EXPECT_EQ(s.est.size(), s.t.size());
  EXPECT_TRUE(std::isnan(s.meas.front()[0]));
}
