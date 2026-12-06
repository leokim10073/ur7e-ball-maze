#include "maze_perception_cpp/image.hpp"

#include <stdexcept>
#include <string>

#include <opencv2/imgproc.hpp>

namespace maze_perception_cpp {

cv::Mat image_to_rgb(const sensor_msgs::msg::Image& msg) {
  int type, code = -1;
  if (msg.encoding == "rgb8") {
    type = CV_8UC3;
  } else if (msg.encoding == "bgr8") {
    type = CV_8UC3, code = cv::COLOR_BGR2RGB;
  } else if (msg.encoding == "rgba8") {
    type = CV_8UC4, code = cv::COLOR_RGBA2RGB;
  } else if (msg.encoding == "bgra8") {
    type = CV_8UC4, code = cv::COLOR_BGRA2RGB;
  } else if (msg.encoding == "mono8") {
    type = CV_8UC1;
  } else {
    throw std::invalid_argument("unsupported image encoding '" + msg.encoding +
                                "' (want one of bgr8, bgra8, mono8, rgb8, rgba8)");
  }
  const size_t pixel = CV_ELEM_SIZE(type);
  if (msg.width * pixel > msg.step || msg.data.size() < static_cast<size_t>(msg.step) * msg.height)
    throw std::invalid_argument("image data too short for " + std::to_string(msg.width) + "x" +
                                std::to_string(msg.height) + " " + msg.encoding + ", step " + std::to_string(msg.step));
  // a header onto the message's data: OpenCV's API takes non-const, nothing here writes to it
  cv::Mat src(static_cast<int>(msg.height), static_cast<int>(msg.width), type,
              const_cast<uint8_t*>(msg.data.data()), msg.step);
  if (code < 0) return src;
  cv::Mat out;
  cv::cvtColor(src, out, code);
  return out;
}

sensor_msgs::msg::Image rgb_to_image(const cv::Mat& img, const std_msgs::msg::Header& header) {
  if (img.type() != CV_8UC3 && img.type() != CV_8UC1)
    throw std::invalid_argument("rgb_to_image wants CV_8UC3 or CV_8UC1");
  sensor_msgs::msg::Image msg;
  msg.header = header;
  msg.height = img.rows;
  msg.width = img.cols;
  msg.encoding = img.channels() == 3 ? "rgb8" : "mono8";
  msg.step = img.cols * img.channels();
  msg.data.resize(static_cast<size_t>(msg.step) * img.rows);
  for (int r = 0; r < img.rows; ++r)
    std::copy(img.ptr(r), img.ptr(r) + msg.step, msg.data.begin() + static_cast<size_t>(r) * msg.step);
  return msg;
}

}  // namespace maze_perception_cpp
