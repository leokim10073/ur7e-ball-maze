#pragma once
// sensor_msgs/Image <-> cv::Mat, without cv_bridge. Port of maze_perception/ros_image.py.

#include <opencv2/core.hpp>
#include <sensor_msgs/msg/image.hpp>

namespace maze_perception_cpp {

/// rgb8, bgr8, rgba8, bgra8 or mono8 -> RGB (CV_8UC3), or gray (CV_8UC1) for mono8. Honors `step`
/// (row padding). For rgb8 the result is a header onto msg.data (no copy): it is valid, and must
/// not be written to, while the message lives. Throws std::invalid_argument for another encoding
/// or data too short for the stated size.
cv::Mat image_to_rgb(const sensor_msgs::msg::Image& msg);

/// RGB (CV_8UC3) or gray (CV_8UC1) -> rgb8 / mono8 message with this header.
sensor_msgs::msg::Image rgb_to_image(const cv::Mat& img, const std_msgs::msg::Header& header);

}  // namespace maze_perception_cpp
