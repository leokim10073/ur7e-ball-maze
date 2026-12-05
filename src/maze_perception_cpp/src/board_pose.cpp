#include "maze_perception_cpp/board_pose.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

namespace maze_perception_cpp {

namespace {

cv::Mat to_64f(const cv::Mat& m, int cols) {
  cv::Mat out;
  m.reshape(1, static_cast<int>(m.total() * m.channels() / cols)).convertTo(out, CV_64F);
  return out;
}

}  // namespace

bool Camera::has_distortion() const {
  for (int i = 0; i < static_cast<int>(D.total()); ++i) {
    if (D.at<double>(i) != 0.0) return true;
  }
  return false;
}

cv::Vec3d BoardPose::rvec() const {
  cv::Vec3d r;
  cv::Rodrigues(R, r);
  return r;
}

std::array<double, 4> BoardPose::quaternion() const {
  const double w = std::sqrt(std::max(0.0, 1.0 + R(0, 0) + R(1, 1) + R(2, 2))) / 2.0;
  const double x = std::copysign(std::sqrt(std::max(0.0, 1.0 + R(0, 0) - R(1, 1) - R(2, 2))) / 2.0, R(2, 1) - R(1, 2));
  const double y = std::copysign(std::sqrt(std::max(0.0, 1.0 - R(0, 0) + R(1, 1) - R(2, 2))) / 2.0, R(0, 2) - R(2, 0));
  const double z = std::copysign(std::sqrt(std::max(0.0, 1.0 - R(0, 0) - R(1, 1) + R(2, 2))) / 2.0, R(1, 0) - R(0, 1));
  const double n = std::sqrt(x * x + y * y + z * z + w * w);
  return {x / n, y / n, z / n, w / n};
}

cv::Mat BoardPose::board_to_pixel(const cv::Mat& points_Nx3, const Camera& camera) const {
  const cv::Mat pts = to_64f(points_Nx3, 3);
  const int n = pts.rows;
  cv::Mat out(n, 2, CV_64F);
  if (camera.D.total() > 5) {  // rational / thin-prism models: leave them to OpenCV
    cv::Mat px;
    cv::projectPoints(pts.reshape(3, n), rvec(), t, camera.K, camera.D, px);
    px.reshape(1, n).copyTo(out);
    return out;
  }
  double d[5] = {0, 0, 0, 0, 0};
  for (int i = 0; i < static_cast<int>(camera.D.total()); ++i) d[i] = camera.D.at<double>(i);
  const double k1 = d[0], k2 = d[1], p1 = d[2], p2 = d[3], k3 = d[4];
  const cv::Matx33d& K = camera.K;
  for (int i = 0; i < n; ++i) {
    const cv::Vec3d p(pts.at<double>(i, 0), pts.at<double>(i, 1), pts.at<double>(i, 2));
    const cv::Vec3d c = R * p + t;
    const double x = c[0] / c[2], y = c[1] / c[2];
    const double r2 = x * x + y * y;
    const double radial = 1 + r2 * (k1 + r2 * (k2 + r2 * k3));
    const double xd = x * radial + 2 * p1 * x * y + p2 * (r2 + 2 * x * x);
    const double yd = y * radial + p1 * (r2 + 2 * y * y) + 2 * p2 * x * y;
    out.at<double>(i, 0) = K(0, 0) * xd + K(0, 1) * yd + K(0, 2);
    out.at<double>(i, 1) = K(1, 1) * yd + K(1, 2);
  }
  return out;
}

cv::Mat BoardPose::pixel_to_board(const cv::Mat& pixels_Nx2, const Camera& camera, double z) const {
  const cv::Mat px = to_64f(pixels_Nx2, 2);
  const int n = px.rows;
  cv::Mat norm;
  if (n > 0) cv::undistortPoints(px.reshape(2, n), norm, camera.K, camera.D);
  norm = norm.reshape(1, n);
  const cv::Matx33d Rt = R.t();
  const cv::Vec3d origin = -(Rt * t);
  const double nan = std::numeric_limits<double>::quiet_NaN();
  cv::Mat out(n, 3, CV_64F);
  for (int i = 0; i < n; ++i) {
    const cv::Vec3d ray = Rt * cv::Vec3d(norm.at<double>(i, 0), norm.at<double>(i, 1), 1.0);  // board frame
    double s = (z - origin[2]) / ray[2];
    if (!(s > 0) || !std::isfinite(s)) s = nan;  // parallel to the plane, or behind the camera
    for (int j = 0; j < 3; ++j) out.at<double>(i, j) = origin[j] + s * ray[j];
  }
  return out;
}

cv::Matx33d BoardPose::plane_homography(const Camera& camera, double z) const {
  const cv::Vec3d c3 = cv::Vec3d(R(0, 2), R(1, 2), R(2, 2)) * z + t;
  const cv::Matx33d M(R(0, 0), R(0, 1), c3[0],
                      R(1, 0), R(1, 1), c3[1],
                      R(2, 0), R(2, 1), c3[2]);
  return camera.K * M;
}

std::optional<BoardPose> estimate_board_pose(const std::map<int, cv::Matx<double, 4, 2>>& corners,
                                             const BoardModel& model, const Camera& camera,
                                             const PoseSettings& settings) {
  std::vector<int> ids;  // std::map iterates in sorted order
  for (const auto& kv : corners) {
    if (model.markers.count(kv.first)) ids.push_back(kv.first);
  }
  if (static_cast<int>(ids.size()) < settings.min_markers) return std::nullopt;

  std::vector<cv::Point3d> obj;
  std::vector<cv::Point2d> img;
  for (int id : ids) {
    const cv::Matx<double, 4, 3> oc = model.marker_corners(id);
    const cv::Matx<double, 4, 2>& ic = corners.at(id);
    for (int i = 0; i < 4; ++i) {
      obj.emplace_back(oc(i, 0), oc(i, 1), oc(i, 2));
      img.emplace_back(ic(i, 0), ic(i, 1));
    }
  }
  // IPPE: the planar solver, no initial guess needed; then Levenberg-Marquardt on all corners
  cv::Mat rvec, tvec;
  if (!cv::solvePnP(obj, img, camera.K, camera.D, rvec, tvec, false, cv::SOLVEPNP_IPPE)) {
    return std::nullopt;
  }
  cv::solvePnPRefineLM(obj, img, camera.K, camera.D, rvec, tvec);
  cv::Matx33d R;
  cv::Rodrigues(rvec, R);
  const cv::Vec3d t(tvec.at<double>(0), tvec.at<double>(1), tvec.at<double>(2));
  // board z must point back toward the camera
  if (t[2] <= 0 || cv::Vec3d(R(0, 2), R(1, 2), R(2, 2)).dot(t) >= 0) return std::nullopt;

  std::vector<cv::Point2d> proj;
  cv::projectPoints(obj, rvec, tvec, camera.K, camera.D, proj);
  double err = 0;
  for (size_t i = 0; i < proj.size(); ++i) {
    err = std::max(err, std::hypot(proj[i].x - img[i].x, proj[i].y - img[i].y));
  }
  if (err > settings.max_reprojection_px) return std::nullopt;
  return BoardPose{R, t, ids, err};
}

namespace {

// 3x3 A with (x, y, 1) = A * (col, row, 1); pixel centers, board +y up the image.
cv::Matx33d rectified_to_board_matrix(const RectifiedSettings& settings) {
  const double s = settings.px_per_m;
  const double x0 = settings.x_range[0], y1 = settings.y_range[1];
  return cv::Matx33d(1 / s, 0, x0 + 0.5 / s,
                     0, -1 / s, y1 - 0.5 / s,
                     0, 0, 1);
}

cv::Mat apply_affine(const cv::Mat& pts_Nx2, const cv::Matx33d& A) {
  const cv::Mat p = to_64f(pts_Nx2, 2);
  cv::Mat out(p.rows, 2, CV_64F);
  for (int i = 0; i < p.rows; ++i) {
    const double u = p.at<double>(i, 0), v = p.at<double>(i, 1);
    out.at<double>(i, 0) = A(0, 0) * u + A(0, 1) * v + A(0, 2);
    out.at<double>(i, 1) = A(1, 0) * u + A(1, 1) * v + A(1, 2);
  }
  return out;
}

// What rectify()'s distorted path keeps of its last call (per thread).
struct MapCache {
  std::vector<double> key;
  cv::Mat map_x, map_y;
  std::vector<double> grid_key;
  cv::Mat grid;  // (h * w) x 2 board (x, y) of every rectified pixel, row by row
};

std::vector<double> settings_key(const RectifiedSettings& s) {
  return {s.x_range[0], s.x_range[1], s.y_range[0], s.y_range[1], s.px_per_m};
}

// (h * w) x 2 board (x, y) of every rectified pixel, row by row; fixed for the settings.
const cv::Mat& board_grid(MapCache& cache, const RectifiedSettings& settings) {
  const std::vector<double> key = settings_key(settings);
  if (cache.grid.empty() || cache.grid_key != key) {
    const cv::Size size = settings.size();
    cv::Mat pix(size.width * size.height, 2, CV_64F);
    int k = 0;
    for (int r = 0; r < size.height; ++r) {
      for (int c = 0; c < size.width; ++c, ++k) {
        pix.at<double>(k, 0) = c;
        pix.at<double>(k, 1) = r;
      }
    }
    cache.grid = rectified_to_board(pix, settings);
    cache.grid_key = key;
  }
  return cache.grid;
}

// rectify()'s pixel map for a distorted camera: the camera pixel of every rectified pixel.
// The last one is kept: in a frame, the ball finder rectifies the image and its coverage with
// the same pose, and the map is most of the cost.
void distorted_map(const BoardPose& pose, const Camera& camera, const RectifiedSettings& settings,
                   double z, cv::Mat& map_x, cv::Mat& map_y) {
  thread_local MapCache cache;
  std::vector<double> key;
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) key.push_back(pose.R(i, j));
  }
  for (int i = 0; i < 3; ++i) key.push_back(pose.t[i]);
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) key.push_back(camera.K(i, j));
  }
  for (int i = 0; i < static_cast<int>(camera.D.total()); ++i) key.push_back(camera.D.at<double>(i));
  key.push_back(-1.0);  // separates D from the rest, so D = [] and D = [0.0, ...] stay different keys
  for (double v : settings_key(settings)) key.push_back(v);
  key.push_back(z);
  if (cache.map_x.empty() || cache.key != key) {
    const cv::Size size = settings.size();
    const cv::Mat& xy = board_grid(cache, settings);
    cv::Mat pts(xy.rows, 3, CV_64F, cv::Scalar(z));
    xy.copyTo(pts.colRange(0, 2));
    const cv::Mat px = pose.board_to_pixel(pts, camera);
    cv::Mat fx, fy;
    px.col(0).convertTo(fx, CV_32F);
    px.col(1).convertTo(fy, CV_32F);
    cache.map_x = fx.clone().reshape(1, size.height);
    cache.map_y = fy.clone().reshape(1, size.height);
    cache.key = key;
  }
  map_x = cache.map_x;
  map_y = cache.map_y;
}

}  // namespace

cv::Mat rectified_to_board(const cv::Mat& pixels_Nx2, const RectifiedSettings& settings) {
  return apply_affine(pixels_Nx2, rectified_to_board_matrix(settings));
}

cv::Mat board_to_rectified(const cv::Mat& points_Nx2, const RectifiedSettings& settings) {
  return apply_affine(points_Nx2, rectified_to_board_matrix(settings).inv());
}

cv::Mat rectify(const cv::Mat& image, const BoardPose& pose, const Camera& camera,
                const RectifiedSettings& settings, double z) {
  const cv::Size size = settings.size();
  cv::Mat out;
  if (!camera.has_distortion()) {
    const cv::Matx33d M = pose.plane_homography(camera, z) * rectified_to_board_matrix(settings);
    cv::warpPerspective(image, out, cv::Mat(M), size, cv::INTER_LINEAR | cv::WARP_INVERSE_MAP);
    return out;
  }
  cv::Mat map_x, map_y;
  distorted_map(pose, camera, settings, z, map_x, map_y);
  cv::remap(image, out, map_x, map_y, cv::INTER_LINEAR);
  return out;
}

cv::Mat rectified_coverage(const BoardPose& pose, const Camera& camera,
                           const RectifiedSettings& settings, double z) {
  const cv::Mat white(camera.height, camera.width, CV_8U, cv::Scalar(255));
  const cv::Mat warped = rectify(white, pose, camera, settings, z);
  cv::Mat mask;
  cv::compare(warped, 255, mask, cv::CMP_EQ);
  mask /= 255;
  return mask;
}

}  // namespace maze_perception_cpp
