#include "maze_perception_cpp/markers.hpp"

#include <stdexcept>
#include <utility>
#include <vector>

#include <opencv2/imgproc.hpp>

namespace maze_perception_cpp {

namespace {

int dictionary_id(const std::string& name) {
  static const std::map<std::string, int> kDicts = {
      {"DICT_4X4_50", cv::aruco::DICT_4X4_50},     {"DICT_4X4_100", cv::aruco::DICT_4X4_100},
      {"DICT_4X4_250", cv::aruco::DICT_4X4_250},   {"DICT_4X4_1000", cv::aruco::DICT_4X4_1000},
      {"DICT_5X5_50", cv::aruco::DICT_5X5_50},     {"DICT_5X5_100", cv::aruco::DICT_5X5_100},
      {"DICT_5X5_250", cv::aruco::DICT_5X5_250},   {"DICT_5X5_1000", cv::aruco::DICT_5X5_1000},
      {"DICT_6X6_50", cv::aruco::DICT_6X6_50},     {"DICT_6X6_100", cv::aruco::DICT_6X6_100},
      {"DICT_6X6_250", cv::aruco::DICT_6X6_250},   {"DICT_6X6_1000", cv::aruco::DICT_6X6_1000},
      {"DICT_7X7_50", cv::aruco::DICT_7X7_50},     {"DICT_7X7_100", cv::aruco::DICT_7X7_100},
      {"DICT_7X7_250", cv::aruco::DICT_7X7_250},   {"DICT_7X7_1000", cv::aruco::DICT_7X7_1000},
      {"DICT_ARUCO_ORIGINAL", cv::aruco::DICT_ARUCO_ORIGINAL},
  };
  auto it = kDicts.find(name);
  if (it == kDicts.end()) throw std::invalid_argument("unknown ArUco dictionary '" + name + "'");
  return it->second;
}

}  // namespace

MarkerDetector::MarkerDetector(const std::string& dictionary, std::set<int> ids)
    : ids_(std::move(ids)),
      dictionary_(cv::aruco::getPredefinedDictionary(dictionary_id(dictionary))),
      params_(cv::aruco::DetectorParameters::create()) {
  params_->cornerRefinementMethod = cv::aruco::CORNER_REFINE_SUBPIX;
}

std::map<int, cv::Matx<double, 4, 2>> MarkerDetector::detect(const cv::Mat& image) const {
  cv::Mat gray;
  if (image.channels() == 1) {
    gray = image;
  } else {
    cv::cvtColor(image, gray, cv::COLOR_RGB2GRAY);
  }
  std::vector<std::vector<cv::Point2f>> corners;
  std::vector<int> ids;
  cv::aruco::detectMarkers(gray, dictionary_, corners, ids, params_);

  std::map<int, cv::Matx<double, 4, 2>> out;
  for (size_t k = 0; k < ids.size(); ++k) {
    const int id = ids[k];
    int count = 0;
    for (int other : ids) count += other == id;
    if (count > 1 || (!ids_.empty() && !ids_.count(id))) continue;
    cv::Matx<double, 4, 2> c;
    for (int i = 0; i < 4; ++i) {
      c(i, 0) = corners[k][i].x;
      c(i, 1) = corners[k][i].y;
    }
    out[id] = c;
  }
  return out;
}

}  // namespace maze_perception_cpp
