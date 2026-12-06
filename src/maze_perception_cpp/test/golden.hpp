// Loads the reference data src/maze_perception/test/make_golden.py wrote (test/data/golden): the
// Python modules' outputs the C++ stages are compared against. Header-only, for the tests.
#pragma once

#include <array>
#include <cmath>
#include <map>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>

namespace maze_perception_cpp {

struct GoldenBall {
  double x, y, score;  // board frame, m
  cv::Point2d pixel;   // (col, row) in the ball-resolution rectified image
};

struct GoldenCase {
  std::string name;
  cv::Mat image_bgr;  // the camera image, 8-bit BGR as cv::imread returns it (convert with COLOR_BGR2RGB)
  cv::Mat K, D;       // 3x3 and 1xN, CV_64F
  int width = 0, height = 0;
  std::map<int, cv::Mat> corners;  // marker id -> 4x2 CV_64F, for each detected id

  bool pose_found = false;
  // valid only when pose_found: the Python pose and everything computed from it
  cv::Mat R, t;                 // 3x3, 3x1 CV_64F: p_camera = R p_board + t
  cv::Vec4d quat{0, 0, 0, 1};   // x, y, z, w
  double reprojection_px = 0;
  cv::Mat walls;                // uint8 (rows x cols), 0/1; row 0 = the -y edge
  cv::Vec2d walls_origin{0, 0}; // board (x, y) of the grid's lower-left corner, m
  double walls_resolution = 0;  // m per cell
  double rect_px_per_m = 0;     // ball_resolution(): the scale of rect / coverage / wall_mask
  double rect_z = 0;            // the plane they are rectified at (= the ball radius), m
  cv::Vec3d nadir{0, 0, 0};     // camera in the board frame, m
  cv::Mat rect;                 // 8-bit BGR rectified image
  cv::Mat coverage;             // 8-bit, 0/255
  cv::Mat wall_mask;            // 8-bit, 0/255
  cv::Mat floor_outline;        // 4x2 CV_64F, board (x, y)
  bool ball_found = false;
  std::optional<GoldenBall> ball;        // set when ball_found
  std::optional<cv::Point2d> ball_true;  // where the ball was drawn, if there is one
};

struct FilterSequence {
  std::vector<double> t;                  // stamps, s
  std::vector<cv::Vec2d> meas;            // NaN, NaN: no measurement
  std::vector<int> returned;              // 0: the step gave nothing (a stamp not newer than the last)
  std::vector<std::array<double, 9>> est; // x, y, vx, vy, cov (2x2 row-major), tracking_ok; zeros if not returned
};

namespace golden_detail {

inline const std::string kDir = MAZE_PERCEPTION_CPP_GOLDEN;

inline cv::Mat read_image(const std::string& path, int flags) {
  cv::Mat img = cv::imread(path, flags);
  if (img.empty()) throw std::runtime_error("golden: cannot read " + path);
  return img;
}

inline cv::Mat mat64(const cv::FileNode& n) {
  cv::Mat m;
  n >> m;
  m.convertTo(m, CV_64F);
  return m;
}

}  // namespace golden_detail

inline GoldenCase load_case(const std::string& name) {
  using namespace golden_detail;
  GoldenCase c;
  c.name = name;
  c.image_bgr = read_image(kDir + "/case_" + name + ".png", cv::IMREAD_COLOR);
  cv::FileStorage fs(kDir + "/case_" + name + ".yml", cv::FileStorage::READ);
  if (!fs.isOpened()) throw std::runtime_error("golden: cannot read case_" + name + ".yml");
  c.K = mat64(fs["K"]);
  c.D = mat64(fs["D"]);
  c.width = static_cast<int>(fs["width"]);
  c.height = static_cast<int>(fs["height"]);
  for (int id = 0; id < 50; ++id) {
    cv::FileNode n = fs["corners_" + std::to_string(id)];
    if (!n.empty()) c.corners[id] = mat64(n);
  }
  c.pose_found = static_cast<int>(fs["pose_found"]) != 0;
  if (!c.pose_found) return c;

  c.R = mat64(fs["R"]);
  c.t = mat64(fs["t"]);
  cv::Mat q = mat64(fs["quat"]);
  c.quat = cv::Vec4d(q.at<double>(0), q.at<double>(1), q.at<double>(2), q.at<double>(3));
  c.reprojection_px = static_cast<double>(fs["reprojection_px"]);
  fs["walls"] >> c.walls;
  cv::Mat o = mat64(fs["walls_origin"]);
  c.walls_origin = cv::Vec2d(o.at<double>(0), o.at<double>(1));
  c.walls_resolution = static_cast<double>(fs["walls_resolution"]);
  c.rect_px_per_m = static_cast<double>(fs["rect_px_per_m"]);
  c.rect_z = static_cast<double>(fs["rect_z"]);
  cv::Mat nd = mat64(fs["nadir"]);
  c.nadir = cv::Vec3d(nd.at<double>(0), nd.at<double>(1), nd.at<double>(2));
  c.floor_outline = mat64(fs["floor_outline"]);
  c.rect = read_image(kDir + "/rect_" + name + ".png", cv::IMREAD_COLOR);
  c.coverage = read_image(kDir + "/cov_" + name + ".png", cv::IMREAD_GRAYSCALE);
  c.wall_mask = read_image(kDir + "/wall_" + name + ".png", cv::IMREAD_GRAYSCALE);

  c.ball_found = static_cast<int>(fs["ball_found"]) != 0;
  if (!fs["ball_true"].empty()) {
    cv::Mat b = mat64(fs["ball_true"]);
    c.ball_true = cv::Point2d(b.at<double>(0), b.at<double>(1));
  }
  if (c.ball_found) {
    cv::Mat p = mat64(fs["ball_pixel"]);
    c.ball = GoldenBall{static_cast<double>(fs["ball_x"]), static_cast<double>(fs["ball_y"]),
                        static_cast<double>(fs["ball_score"]), cv::Point2d(p.at<double>(0), p.at<double>(1))};
  }
  return c;
}

inline FilterSequence load_filter_sequence() {
  using namespace golden_detail;
  cv::FileStorage fs(kDir + "/filter_sequence.yml", cv::FileStorage::READ);
  if (!fs.isOpened()) throw std::runtime_error("golden: cannot read filter_sequence.yml");
  cv::Mat t = mat64(fs["t"]), meas = mat64(fs["meas"]), ret = mat64(fs["returned"]), est = mat64(fs["est"]);
  FilterSequence s;
  for (int i = 0; i < t.rows; ++i) {
    s.t.push_back(t.at<double>(i));
    s.meas.emplace_back(meas.at<double>(i, 0), meas.at<double>(i, 1));
    s.returned.push_back(static_cast<int>(ret.at<double>(i)));
    std::array<double, 9> e{};
    for (int j = 0; j < 9; ++j) e[j] = est.at<double>(i, j);
    s.est.push_back(e);
  }
  return s;
}

}  // namespace maze_perception_cpp
