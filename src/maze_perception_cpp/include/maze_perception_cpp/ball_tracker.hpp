#pragma once
// The ball tracker as a ROS 2 component: board pose (board_node.py), ball and filter (ball_node.py)
// per camera frame, in C++ so that it keeps up with the camera's raw images.

#include <memory>
#include <optional>
#include <set>
#include <string>
#include <vector>

#include <opencv2/core.hpp>
#include <rclcpp/rclcpp.hpp>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <maze_interfaces/msg/ball_state.hpp>
#include <maze_interfaces/msg/maze_map.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <tf2_ros/transform_broadcaster.h>

#include "maze_perception_cpp/ball.hpp"
#include "maze_perception_cpp/ball_filter.hpp"
#include "maze_perception_cpp/board_pose.hpp"
#include "maze_perception_cpp/config.hpp"
#include "maze_perception_cpp/markers.hpp"

namespace maze_perception_cpp {

/// The walls of a contract-1 map: wall (100) and unknown (-1) cells are walls (any value != 0).
WallGrid walls_from_map(const maze_interfaces::msg::MazeMap& msg);

class BallTracker : public rclcpp::Node {
 public:
  explicit BallTracker(const rclcpp::NodeOptions& options);

 private:
  void on_info(sensor_msgs::msg::CameraInfo::ConstSharedPtr msg);  // try/catch around handle_info
  void handle_info(const sensor_msgs::msg::CameraInfo& msg);
  void on_map(maze_interfaces::msg::MazeMap::ConstSharedPtr msg);
  void on_image(sensor_msgs::msg::Image::ConstSharedPtr msg);  // try/catch around handle_image
  void handle_image(const sensor_msgs::msg::Image::ConstSharedPtr& msg);
  void publish_pose(const std_msgs::msg::Header& header, const BoardPose& pose);
  void log_stats();

  PerceptionConfig cfg_;
  std::string board_frame_;
  bool publish_tf_ = true;
  std::optional<std::chrono::steady_clock::duration> rectified_period_;
  std::optional<std::chrono::steady_clock::time_point> last_rectified_;

  std::unique_ptr<MarkerDetector> detector_;
  std::optional<BallFilter> filter_;
  std::optional<Camera> camera_;
  std::optional<WallGrid> walls_;

  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr image_pub_;
  rclcpp::Publisher<maze_interfaces::msg::BallState>::SharedPtr state_pub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
  rclcpp::Subscription<maze_interfaces::msg::MazeMap>::SharedPtr map_sub_;
  rclcpp::TimerBase::SharedPtr stats_timer_;

  // the 10 s window of the log
  struct Stats {
    int frames = 0, found = 0, ball_frames = 0, seen = 0;
    double busy_s = 0;
    std::vector<double> latency_ms;
    std::chrono::steady_clock::time_point since = std::chrono::steady_clock::now();
  } stats_;
};

}  // namespace maze_perception_cpp
