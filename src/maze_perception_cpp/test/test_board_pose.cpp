#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>

#include "golden.hpp"
#include "maze_perception_cpp/config.hpp"

using namespace maze_perception_cpp;

TEST(Golden, LoadsEveryCase) {
  for (const char* name : {"level", "tilted", "wall_corner", "distorted", "no_ball", "two_markers", "dark_ball"}) {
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

// ---- Task 4: markers and board pose, against the Python modules' outputs ----

#include <set>

#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

#include "maze_perception_cpp/board_pose.hpp"
#include "maze_perception_cpp/markers.hpp"

namespace {

const char* const kCases[] = {"level", "tilted", "wall_corner", "distorted", "no_ball", "two_markers", "dark_ball"};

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

std::map<int, cv::Matx<double, 4, 2>> golden_corners(const GoldenCase& c) {
  std::map<int, cv::Matx<double, 4, 2>> out;
  for (const auto& kv : c.corners) out[kv.first] = cv::Matx<double, 4, 2>(kv.second);
  return out;
}

std::map<int, cv::Matx<double, 4, 2>> detect(const GoldenCase& c) {
  std::set<int> ids;
  for (const auto& kv : config().board.markers) ids.insert(kv.first);
  MarkerDetector detector(config().board.dictionary, ids);
  cv::Mat rgb;
  cv::cvtColor(c.image_bgr, rgb, cv::COLOR_BGR2RGB);
  return detector.detect(rgb);
}

// the angle of R_a^T R_b, deg
double angle_deg(const cv::Matx33d& a, const cv::Matx33d& b) {
  const cv::Matx33d d = a.t() * b;
  const double c = std::clamp((d(0, 0) + d(1, 1) + d(2, 2) - 1.0) / 2.0, -1.0, 1.0);
  return std::acos(c) * 180.0 / CV_PI;
}

double max_corner_error(const GoldenCase& c, const std::map<int, cv::Matx<double, 4, 2>>& got) {
  double worst = 0;
  for (const auto& kv : got) {
    auto it = c.corners.find(kv.first);
    if (it == c.corners.end()) continue;
    for (int i = 0; i < 4; ++i) {
      worst = std::max(worst, std::hypot(kv.second(i, 0) - it->second.at<double>(i, 0),
                                         kv.second(i, 1) - it->second.at<double>(i, 1)));
    }
  }
  return worst;
}

// The golden corners come from OpenCV 4.10; the system C++ OpenCV is 4.5.4. Their sub-pixel corner
// refinement differs, with equal pose accuracy against ground truth (60 synthetic renders), so
// detection from C++ is compared with these looser tolerances.
constexpr double kCrossVersionCornerPx = 1.0;
constexpr double kCrossVersionTmm = 1.0;
constexpr double kCrossVersionRdeg = 0.5;
constexpr double kCrossVersionReprojPx = 0.5;

// checks a pose against the golden one and prints the numbers; the tolerances are the strict
// parity ones when the corners are the golden ones, else the cross-version ones
void expect_pose_matches(const GoldenCase& c, const std::optional<BoardPose>& pose, const char* what,
                         bool strict) {
  ASSERT_EQ(pose.has_value(), c.pose_found) << what;
  if (!c.pose_found) return;
  const cv::Vec3d t_py(c.t.at<double>(0), c.t.at<double>(1), c.t.at<double>(2));
  const double t_mm = cv::norm(pose->t - t_py) * 1000.0;
  const double r_deg = angle_deg(pose->R, cv::Matx33d(c.R));
  const double reproj = std::abs(pose->reprojection_px - c.reprojection_px);
  std::printf("[numbers] %-12s %-14s t %.4f mm  R %.5f deg  reproj diff %.5f px\n", c.name.c_str(), what, t_mm,
              r_deg, reproj);
  EXPECT_LT(t_mm, strict ? 0.5 : kCrossVersionTmm) << what;
  EXPECT_LT(r_deg, strict ? 0.05 : kCrossVersionRdeg) << what;
  EXPECT_LT(reproj, strict ? 0.05 : kCrossVersionReprojPx) << what;
  std::vector<int> ids;
  for (const auto& kv : c.corners) ids.push_back(kv.first);
  EXPECT_EQ(pose->marker_ids, ids) << what;
}

}  // namespace

TEST(Markers, CornersMatchPython) {
  for (const char* name : kCases) {
    SCOPED_TRACE(name);
    const GoldenCase c = load_case(name);
    const auto got = detect(c);
    std::set<int> got_ids, want_ids;
    for (const auto& kv : got) got_ids.insert(kv.first);
    for (const auto& kv : c.corners) want_ids.insert(kv.first);
    std::printf("[numbers] %-12s ids found %zu/%zu  max corner error %.5f px\n", name, got_ids.size(),
                want_ids.size(), max_corner_error(c, got));
    EXPECT_EQ(got_ids, want_ids);
    EXPECT_LE(max_corner_error(c, got), kCrossVersionCornerPx);
  }
}

TEST(Markers, UnknownDictionaryThrows) {
  EXPECT_THROW(MarkerDetector("DICT_NOPE", {}), std::invalid_argument);
}

TEST(BoardPose, MatchesPythonFromGoldenCorners) {
  for (const char* name : kCases) {
    SCOPED_TRACE(name);
    const GoldenCase c = load_case(name);
    expect_pose_matches(c, estimate_board_pose(golden_corners(c), config().board, camera_of(c), config().pose),
                        "golden corners", true);
  }
}

TEST(BoardPose, MatchesPython) {
  for (const char* name : kCases) {
    SCOPED_TRACE(name);
    const GoldenCase c = load_case(name);
    expect_pose_matches(c, estimate_board_pose(detect(c), config().board, camera_of(c), config().pose),
                        "C++ corners", false);
  }
}

TEST(BoardPose, QuaternionRoundTrip) {
  const GoldenCase c = load_case("tilted");
  ASSERT_TRUE(c.pose_found);
  BoardPose pose{cv::Matx33d(c.R), cv::Vec3d(c.t.at<double>(0), c.t.at<double>(1), c.t.at<double>(2)), {}, 0};
  const auto q = pose.quaternion();
  const double x = q[0], y = q[1], z = q[2], w = q[3];
  const cv::Matx33d R(1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w),
                      2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w),
                      2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y));
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) EXPECT_NEAR(R(i, j), pose.R(i, j), 1e-9);
  }
  for (int i = 0; i < 4; ++i) EXPECT_NEAR(q[i], c.quat[i], 1e-9) << i;
}

TEST(BoardPose, PixelBoardRoundTrip) {
  const GoldenCase c = load_case("distorted");
  ASSERT_TRUE(c.pose_found);
  const Camera cam = camera_of(c);
  ASSERT_TRUE(cam.has_distortion());
  const auto pose = estimate_board_pose(golden_corners(c), config().board, cam, config().pose);
  ASSERT_TRUE(pose.has_value());
  const double z = 0.0125;
  cv::Mat pts(25, 3, CV_64F);
  for (int i = 0; i < 5; ++i) {
    for (int j = 0; j < 5; ++j) {
      pts.at<double>(i * 5 + j, 0) = -0.1 + 0.05 * i;
      pts.at<double>(i * 5 + j, 1) = -0.1 + 0.05 * j;
      pts.at<double>(i * 5 + j, 2) = z;
    }
  }
  const cv::Mat px = pose->board_to_pixel(pts, cam);
  const cv::Mat back = pose->pixel_to_board(px, cam, z);
  ASSERT_EQ(back.rows, 25);
  for (int i = 0; i < 25; ++i) {
    for (int j = 0; j < 3; ++j) EXPECT_NEAR(back.at<double>(i, j), pts.at<double>(i, j), 1e-6) << i << "," << j;
  }
}

TEST(BoardPose, RationalModelUsesProjectPoints) {
  const GoldenCase c = load_case("distorted");
  Camera cam = camera_of(c);
  cam.D = (cv::Mat_<double>(1, 8) << -0.2, 0.1, 0.001, -0.002, 0.01, 0.3, -0.05, 0.02);
  const auto pose = estimate_board_pose(golden_corners(c), config().board, camera_of(c), config().pose);
  ASSERT_TRUE(pose.has_value());
  cv::Mat pts(4, 3, CV_64F);
  const double v[4][3] = {{0, 0, 0}, {0.05, -0.04, 0.01}, {-0.1, 0.08, 0}, {0.12, 0.1, 0.02}};
  for (int i = 0; i < 4; ++i) {
    for (int j = 0; j < 3; ++j) pts.at<double>(i, j) = v[i][j];
  }
  const cv::Mat got = pose->board_to_pixel(pts, cam);
  cv::Mat want;
  cv::projectPoints(pts.reshape(3, 4), pose->rvec(), pose->t, cam.K, cam.D, want);
  want = want.reshape(1, 4);
  for (int i = 0; i < 4; ++i) {
    for (int j = 0; j < 2; ++j) EXPECT_NEAR(got.at<double>(i, j), want.at<double>(i, j), 1e-9);
  }
}

// ---- Task 5: rectification, against the Python module's output (with the Python pose) ----

#include "maze_perception_cpp/ball.hpp"

TEST(Rectify, MatchesPython) {
  for (const char* name : kCases) {
    SCOPED_TRACE(name);
    const GoldenCase c = load_case(name);
    if (!c.pose_found) continue;
    const Camera cam = camera_of(c);
    const BoardPose pose{cv::Matx33d(c.R), cv::Vec3d(c.t.at<double>(0), c.t.at<double>(1), c.t.at<double>(2)), {}, 0};
    const RectifiedSettings rs = ball_resolution(config().ball, config().rectified);
    ASSERT_EQ(rs.px_per_m, c.rect_px_per_m);
    ASSERT_EQ(config().ball.radius, c.rect_z);

    cv::Mat rgb, want_rgb;
    cv::cvtColor(c.image_bgr, rgb, cv::COLOR_BGR2RGB);
    cv::cvtColor(c.rect, want_rgb, cv::COLOR_BGR2RGB);
    const cv::Mat got = rectify(rgb, pose, cam, rs, c.rect_z);
    ASSERT_EQ(got.size(), want_rgb.size());
    ASSERT_EQ(got.type(), want_rgb.type());
    cv::Mat diff;
    cv::absdiff(got, want_rgb, diff);
    double max_diff;
    cv::minMaxLoc(diff.reshape(1), nullptr, &max_diff);
    const cv::Scalar m = cv::mean(diff);
    const double mean_diff = (m[0] + m[1] + m[2]) / 3.0;

    const cv::Mat cov = rectified_coverage(pose, cam, rs, c.rect_z);
    ASSERT_EQ(cov.size(), c.coverage.size());
    cv::Mat cov_want = c.coverage / 255, cov_diff;
    cv::compare(cov, cov_want, cov_diff, cv::CMP_NE);
    const double cov_pct = 100.0 * cv::countNonZero(cov_diff) / static_cast<double>(cov.total());
    std::printf("[numbers] %-12s rect mean |diff| %.3g  max %.0f  coverage differs %.3g %%\n", name, mean_diff,
                max_diff, cov_pct);
    EXPECT_LE(mean_diff, 0.5);
    EXPECT_LE(max_diff, 3.0);
    EXPECT_LE(cov_pct, 0.5);
  }
}
