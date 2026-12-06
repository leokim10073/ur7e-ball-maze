// The ball finder (ball.cpp) against ball.py's outputs (test/data/golden). Every stage is run from the
// Python pose, so only the port is tested: C++ marker detection (OpenCV 4.5 vs 4.10) is not in it.
#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

#include <opencv2/imgproc.hpp>

#include "golden.hpp"
#include "maze_perception_cpp/ball.hpp"
#include "maze_perception_cpp/board_pose.hpp"
#include "maze_perception_cpp/config.hpp"

using namespace maze_perception_cpp;

namespace {

// the cases with a pose (two_markers has none)
const char* const kPoseCases[] = {"level", "tilted", "wall_corner", "distorted", "no_ball", "dark_ball"};

constexpr double kBallTolMm = 0.2;
constexpr double kScoreTol = 0.02;

const PerceptionConfig& config() {
  static const PerceptionConfig c = load_perception_config(MAZE_PERCEPTION_CONFIG);
  return c;
}

Camera camera_of(const GoldenCase& c) {
  Camera cam;
  cam.K = cv::Matx33d(c.K);
  cam.D = c.D.clone();
  cam.width = c.width;
  cam.height = c.height;
  return cam;
}

BoardPose pose_of(const GoldenCase& c) {
  return BoardPose{cv::Matx33d(c.R), cv::Vec3d(c.t.at<double>(0), c.t.at<double>(1), c.t.at<double>(2)), {}, 0};
}

WallGrid walls_of(const GoldenCase& c) { return WallGrid{c.walls.clone(), c.walls_origin, c.walls_resolution}; }

cv::Mat rgb_of(const cv::Mat& bgr) {
  cv::Mat rgb;
  cv::cvtColor(bgr, rgb, cv::COLOR_BGR2RGB);
  return rgb;
}

double pct_differing(const cv::Mat& got01, const cv::Mat& want0255) {
  cv::Mat a = got01 != 0, b = want0255 != 0, d;
  cv::compare(a, b, d, cv::CMP_NE);
  return 100.0 * cv::countNonZero(d) / static_cast<double>(d.total());
}

void expect_ball_matches(const GoldenCase& c, const std::optional<BallDetection>& got, const char* what) {
  ASSERT_EQ(got.has_value(), c.ball.has_value()) << what;
  if (!got) {
    std::printf("[numbers] %-12s %-10s no ball (as Python)\n", c.name.c_str(), what);
    return;
  }
  const double dx = (got->x - c.ball->x) * 1000.0, dy = (got->y - c.ball->y) * 1000.0;
  const double ds = got->score - c.ball->score;
  std::printf("[numbers] %-12s %-10s x err %+.2e mm  y err %+.2e mm  score diff %+.2e  pixel (%.3f, %.3f) vs "
              "(%.3f, %.3f)\n",
              c.name.c_str(), what, dx, dy, ds, got->pixel.x, got->pixel.y, c.ball->pixel.x, c.ball->pixel.y);
  EXPECT_LE(std::abs(dx), kBallTolMm) << what;
  EXPECT_LE(std::abs(dy), kBallTolMm) << what;
  EXPECT_LE(std::abs(ds), kScoreTol) << what;
}

}  // namespace

TEST(Ball, ShadowOffset) {
  RectifiedSettings s = config().rectified;
  s.px_per_m = 1120;
  const cv::Vec2d off = shadow_offset(0.1, 0, {0, 0, 1.0}, 0.0125, s);
  EXPECT_NEAR(off[0], -1.4, 1e-12);
  EXPECT_NEAR(off[1], 0.0, 1e-12);
}

TEST(Ball, BallResolution) {
  const RectifiedSettings rs = ball_resolution(config().ball, config().rectified);
  EXPECT_EQ(rs.px_per_m, std::min(config().rectified.px_per_m, BALL_PX / config().ball.radius));
  EXPECT_EQ(rs.x_range, config().rectified.x_range);
  EXPECT_EQ(rs.y_range, config().rectified.y_range);
}

TEST(Ball, WallMaskMatchesPython) {
  for (const char* name : kPoseCases) {
    SCOPED_TRACE(name);
    const GoldenCase c = load_case(name);
    ASSERT_TRUE(c.pose_found);
    const Camera cam = camera_of(c);
    const BoardPose pose = pose_of(c);
    const RectifiedSettings rs = ball_resolution(config().ball, config().rectified);
    const cv::Mat mask = wall_mask(pose, cam, walls_of(c), config().ball, rs, c.rect_z);
    ASSERT_EQ(mask.size(), c.wall_mask.size());
    ASSERT_EQ(mask.type(), CV_8U);
    const double pct = pct_differing(mask, c.wall_mask);

    const cv::Mat outline = floor_outline(pose, cam, config().ball, c.rect_z);
    ASSERT_EQ(outline.rows, 4);
    ASSERT_EQ(outline.cols, 2);
    double worst = 0;
    for (int i = 0; i < 4; ++i) {
      for (int j = 0; j < 2; ++j) {
        worst = std::max(worst, std::abs(outline.at<double>(i, j) - c.floor_outline.at<double>(i, j)));
      }
    }
    std::printf("[numbers] %-12s wall mask differs %.3g %%  floor outline max err %.3g m\n", name, pct, worst);
    EXPECT_LE(pct, 0.5);
    EXPECT_LE(worst, 1e-9);
  }
}

TEST(Ball, FindBallMatchesPython) {
  for (const char* name : kPoseCases) {
    SCOPED_TRACE(name);
    const GoldenCase c = load_case(name);
    ASSERT_TRUE(c.pose_found);
    const RectifiedSettings rs = ball_resolution(config().ball, config().rectified);
    const cv::Mat valid = c.coverage != 0, walls = c.wall_mask != 0;
    expect_ball_matches(c, find_ball(rgb_of(c.rect), config().ball, rs, valid, c.floor_outline, walls, c.nadir),
                        "find_ball");
  }
}

TEST(Ball, LocateBallMatchesPython) {
  for (const char* name : kPoseCases) {
    SCOPED_TRACE(name);
    const GoldenCase c = load_case(name);
    ASSERT_TRUE(c.pose_found);
    const WallGrid grid = walls_of(c);
    expect_ball_matches(c,
                        locate_ball(rgb_of(c.image_bgr), pose_of(c), camera_of(c), config().ball,
                                    config().rectified, &grid),
                        "locate");
  }
}

// A wall-clock gate: run only on request (MAZE_PERCEPTION_PERF=1) and in an optimized build, so
// Debug, sanitizer or coverage builds and a loaded machine do not fail the default test run.
TEST(Ball, LocateBallTime) {
#ifndef NDEBUG
  GTEST_SKIP() << "timing needs an optimized build (NDEBUG)";
#endif
  const char* perf = std::getenv("MAZE_PERCEPTION_PERF");
  if (perf == nullptr || std::string(perf) != "1") GTEST_SKIP() << "set MAZE_PERCEPTION_PERF=1 to run";
  const GoldenCase c = load_case("distorted");
  ASSERT_TRUE(c.pose_found);
  const WallGrid grid = walls_of(c);
  const cv::Mat rgb = rgb_of(c.image_bgr);
  const BoardPose pose = pose_of(c);
  const Camera cam = camera_of(c);
  ASSERT_TRUE(locate_ball(rgb, pose, cam, config().ball, config().rectified, &grid).has_value());  // warm-up
  std::vector<double> ms;
  for (int i = 0; i < 50; ++i) {
    const auto t0 = std::chrono::steady_clock::now();
    const auto det = locate_ball(rgb, pose, cam, config().ball, config().rectified, &grid);
    const auto t1 = std::chrono::steady_clock::now();
    ASSERT_TRUE(det.has_value());
    ms.push_back(std::chrono::duration<double, std::milli>(t1 - t0).count());
  }
  std::sort(ms.begin(), ms.end());
  const double median = (ms[24] + ms[25]) / 2.0;
  std::printf("[numbers] locate_ball on distorted: median %.3f ms over 50 runs (min %.3f, max %.3f)\n", median,
              ms.front(), ms.back());
  EXPECT_LE(median, 6.0);
}
