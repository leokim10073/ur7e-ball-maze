#pragma once
// Board pose from the ArUco corners, and the geometry built on it: pixel <-> board plane, and a
// rectified top-down image of the board. Port of maze_perception/board_pose.py.
//
// Frames: the camera frame is the ROS optical frame (z forward, x right, y down); the board frame
// is the sim's (origin at the plate center, z up, z = 0 on the maze floor), in m.

#include <array>
#include <map>
#include <optional>
#include <vector>

#include <opencv2/core.hpp>

#include "maze_perception_cpp/config.hpp"

namespace maze_perception_cpp {

/// Pinhole intrinsics and distortion, as in sensor_msgs/CameraInfo (plumb_bob).
struct Camera {
  cv::Matx33d K;
  cv::Mat D;  // 1xN or Nx1 CV_64F, N may be 0
  int width = 0, height = 0;

  bool has_distortion() const;
};

/// The board in the camera frame: p_camera = R * p_board + t.
struct BoardPose {
  cv::Matx33d R;
  cv::Vec3d t;
  std::vector<int> marker_ids;
  double reprojection_px = 0;  // worst corner, px

  cv::Vec3d rvec() const;

  /// Board orientation in the camera frame as (x, y, z, w), the order ROS messages use.
  std::array<double, 4> quaternion() const;

  /// (N, 3) board points -> (N, 2) pixels, with the camera's distortion.
  ///
  /// plumb_bob (k1, k2, p1, p2[, k3]) by hand, as cv::projectPoints computes it: rectify()
  /// projects every pixel of the rectified image (~110k points) several times a frame, and
  /// projectPoints, which also builds the Jacobians, is far slower. Rational / thin-prism models
  /// (more than 5 coefficients) are left to OpenCV. Returns CV_64F Nx2.
  cv::Mat board_to_pixel(const cv::Mat& points_Nx3, const Camera& camera) const;

  /// (N, 2) pixels -> (N, 3) board points where each pixel's ray meets the plane at height z
  /// above the floor (z = ball radius for the ball's center). NaN for a ray parallel to it or
  /// behind the camera. Returns CV_64F Nx3.
  cv::Mat pixel_to_board(const cv::Mat& pixels_Nx2, const Camera& camera, double z = 0.0) const;

  /// 3x3 H with pixel ~ H * (x, y, 1) for board points (x, y, z); ignores distortion.
  cv::Matx33d plane_homography(const Camera& camera, double z = 0.0) const;
};

/// Fit the board pose to the detected marker corners ({id: 4x2 px}).
///
/// nullopt when fewer than settings.min_markers board markers were seen, when the fit puts the
/// board behind the camera or facing away from it, or when a corner reprojects farther than
/// settings.max_reprojection_px (a misread or partly hidden marker).
std::optional<BoardPose> estimate_board_pose(const std::map<int, cv::Matx<double, 4, 2>>& corners,
                                             const BoardModel& model, const Camera& camera,
                                             const PoseSettings& settings);

/// 3x3 A with (x, y, 1) = A * (col, row, 1); pixel centers, board +y up the image.
cv::Matx33d rectified_to_board_matrix(const RectifiedSettings& settings);

/// (N, 2) rectified-image pixels (col, row) -> (N, 2) board (x, y), m.
cv::Mat rectified_to_board(const cv::Mat& pixels_Nx2, const RectifiedSettings& settings);

/// (N, 2) board (x, y), m -> (N, 2) rectified-image pixels (col, row).
cv::Mat board_to_rectified(const cv::Mat& points_Nx2, const RectifiedSettings& settings);

/// Top-down image of the board plane at height z: column = board +x, up = board +y,
/// settings.px_per_m pixels per meter. Areas outside the camera image are black.
///
/// For a distorted camera the pixel map is the cost; the last one (pose, camera, settings, z) is
/// kept, per thread, because in a frame the ball finder rectifies the image and its coverage with
/// the same pose.
cv::Mat rectify(const cv::Mat& image, const BoardPose& pose, const Camera& camera,
                const RectifiedSettings& settings, double z = 0.0);

/// (height, width) CV_8U, 1 where the rectified image comes from inside the camera image.
/// Elsewhere rectify() leaves black, which must not be read as a dark wall. Pixels at the
/// image border, blended with the outside, count as outside.
cv::Mat rectified_coverage(const BoardPose& pose, const Camera& camera,
                           const RectifiedSettings& settings, double z = 0.0);

}  // namespace maze_perception_cpp
