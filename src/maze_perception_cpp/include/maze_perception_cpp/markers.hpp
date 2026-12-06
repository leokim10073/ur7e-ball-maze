#pragma once
// ArUco detection. Port of maze_perception/markers.py (the C++ side only has the OpenCV 4.5 API
// of libopencv-contrib; the Python module's new-API branch has no counterpart here).

#include <map>
#include <set>
#include <string>

#include <opencv2/aruco.hpp>
#include <opencv2/core.hpp>

namespace maze_perception_cpp {

/// Finds the board's ArUco markers in an image.
///
/// Corners are refined to sub-pixel accuracy; the pose is fitted to them, so this matters more
/// than detection speed. An id seen twice in one image is dropped, since its corners are ambiguous.
class MarkerDetector {
 public:
  /// dictionary: an OpenCV name such as "DICT_4X4_50" (throws std::invalid_argument if unknown).
  /// ids: the ids to keep; empty keeps every id found.
  MarkerDetector(const std::string& dictionary, std::set<int> ids);

  /// {id: 4x2 corners in pixels}, OpenCV's corner order. image: RGB (CV_8UC3) or gray (CV_8UC1).
  std::map<int, cv::Matx<double, 4, 2>> detect(const cv::Mat& image) const;

 private:
  std::set<int> ids_;
  cv::Ptr<cv::aruco::Dictionary> dictionary_;
  cv::Ptr<cv::aruco::DetectorParameters> params_;
};

}  // namespace maze_perception_cpp
