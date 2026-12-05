// board_node.py + ball_node.py as one component. Per camera frame: ArUco markers, board pose,
// the ball in the rectified image, the Kalman filter, /ball/state.
#include "maze_perception_cpp/ball_tracker.hpp"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <stdexcept>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <opencv2/imgproc.hpp>
#include <rclcpp_components/register_node_macro.hpp>

#include "maze_perception_cpp/image.hpp"

namespace maze_perception_cpp {

using maze_interfaces::msg::BallState;
using maze_interfaces::msg::MazeMap;
using sensor_msgs::msg::CameraInfo;
using sensor_msgs::msg::Image;
using Clock = std::chrono::steady_clock;

namespace {

constexpr auto kStatsPeriod = std::chrono::seconds(10);

// newest frame only: a late image is worth less than the next one
rclcpp::QoS sensor_qos() { return rclcpp::QoS(rclcpp::KeepLast(1)).best_effort(); }

double seconds_of(const builtin_interfaces::msg::Time& t) { return t.sec + t.nanosec * 1e-9; }

PerceptionConfig load_config(rclcpp::Node& node, double ball_radius) {
  // the default is looked up only when no config was given: maze_perception need not be installed
  std::string path = node.declare_parameter("config", std::string());
  if (path.empty())
    path = ament_index_cpp::get_package_share_directory("maze_perception") + "/config/perception.yaml";
  PerceptionConfig cfg = load_perception_config(path);
  if (ball_radius > 0) {  // the real ball, while perception.yaml still has the sim's
    cfg.ball.radius = ball_radius;
    RCLCPP_INFO(node.get_logger(), "ball radius %.1f mm (ball_radius parameter)", 1000 * ball_radius);
  }
  return cfg;
}

}  // namespace

WallGrid walls_from_map(const MazeMap& msg) {
  const auto& g = msg.walls;
  if (g.data.size() != static_cast<size_t>(g.info.width) * g.info.height)
    throw std::invalid_argument("maze map: data size does not match width x height");
  cv::Mat cells(static_cast<int>(g.info.height), static_cast<int>(g.info.width), CV_8U);
  for (int r = 0; r < cells.rows; ++r)
    for (int c = 0; c < cells.cols; ++c)
      cells.at<uint8_t>(r, c) = g.data[static_cast<size_t>(r) * cells.cols + c] != 0;
  return WallGrid{cells, cv::Vec2d(g.info.origin.position.x, g.info.origin.position.y), g.info.resolution};
}

BallTracker::BallTracker(const rclcpp::NodeOptions& options) : rclcpp::Node("ball_tracker", options) {
  cfg_ = load_config(*this, declare_parameter("ball_radius", 0.0));
  filter_.emplace(cfg_.tracking);
  const std::string image_topic = declare_parameter("image_topic", "/camera/image_raw");
  const std::string info_topic = declare_parameter("camera_info_topic", "/camera/camera_info");
  board_frame_ = declare_parameter("board_frame", "maze_board");
  publish_tf_ = declare_parameter("publish_tf", true);
  const double rate = declare_parameter("rectified_rate", 5.0);
  if (rate > 0) rectified_period_ = std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(1.0 / rate));

  std::set<int> ids;
  for (const auto& m : cfg_.board.markers) ids.insert(m.first);
  detector_ = std::make_unique<MarkerDetector>(cfg_.board.dictionary, ids);

  pose_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>("/perception/board_pose", 10);
  image_pub_ = create_publisher<Image>("/perception/board_image", 1);
  state_pub_ = create_publisher<BallState>("/ball/state", sensor_qos());
  if (publish_tf_) tf_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
  info_sub_ = create_subscription<CameraInfo>(info_topic, sensor_qos(),
                                              [this](CameraInfo::ConstSharedPtr m) { on_info(std::move(m)); });
  image_sub_ = create_subscription<Image>(image_topic, sensor_qos(),
                                          [this](Image::ConstSharedPtr m) { on_image(std::move(m)); });
  // contract 1: /maze/map is published once, latched
  // Humble's intra-process path rejects non-volatile durability: this subscription stays on DDS
  rclcpp::SubscriptionOptions map_options;
  map_options.use_intra_process_comm = rclcpp::IntraProcessSetting::Disable;
  map_sub_ = create_subscription<MazeMap>("/maze/map", rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local(),
                                          [this](MazeMap::ConstSharedPtr m) { on_map(std::move(m)); }, map_options);
  stats_timer_ = create_wall_timer(kStatsPeriod, [this] { log_stats(); });
  RCLCPP_INFO(get_logger(), "ball_tracker on %s, ArUco %s, %zu marker ids, min_markers %d", image_topic.c_str(),
              cfg_.board.dictionary.c_str(), ids.size(), cfg_.pose.min_markers);
}

// on_info and on_image catch everything: in the real-camera container a throw out of a callback
// would take usb_cam down with the tracker, so a bad frame or camera_info is logged and skipped.
void BallTracker::on_info(CameraInfo::ConstSharedPtr msg) {
  try {
    handle_info(*msg);
  } catch (const cv::Exception& e) {
    RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 1000, "camera_info skipped (OpenCV): %s", e.what());
  } catch (const std::exception& e) {
    RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 1000, "camera_info skipped: %s", e.what());
  }
}

void BallTracker::handle_info(const CameraInfo& m) {
  if (m.distortion_model != "" && m.distortion_model != "plumb_bob" && m.distortion_model != "rational_polynomial") {
    RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 10000, "unsupported distortion model '%s'",
                          m.distortion_model.c_str());
    return;
  }
  Camera cam;
  cam.K = cv::Matx33d(m.k.data());
  cam.D = cv::Mat(1, static_cast<int>(m.d.size()), CV_64F);
  std::copy(m.d.begin(), m.d.end(), cam.D.ptr<double>());
  cam.width = static_cast<int>(m.width);
  cam.height = static_cast<int>(m.height);
  camera_ = cam;
}

void BallTracker::on_map(MazeMap::ConstSharedPtr msg) {
  try {
    walls_ = walls_from_map(*msg);
  } catch (const std::invalid_argument& e) {
    RCLCPP_ERROR(get_logger(), "%s", e.what());
    return;
  }
  RCLCPP_INFO(get_logger(), "maze map '%s': %d wall cells", msg->source.c_str(), cv::countNonZero(walls_->cells));
}

void BallTracker::on_image(Image::ConstSharedPtr msg) {
  try {
    handle_image(msg);
  } catch (const cv::Exception& e) {
    RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 1000, "frame skipped (OpenCV): %s", e.what());
  } catch (const std::exception& e) {
    RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 1000, "frame skipped: %s", e.what());
  }
}

void BallTracker::handle_image(const Image::ConstSharedPtr& msg) {
  if (!camera_) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "no camera_info yet");
    return;
  }
  const auto t0 = Clock::now();
  cv::Mat img;
  try {
    img = image_to_rgb(*msg);
  } catch (const std::invalid_argument& e) {
    RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 10000, "%s", e.what());
    return;
  }
  const auto corners = detector_->detect(img);
  if (img.channels() == 1) cv::cvtColor(img, img, cv::COLOR_GRAY2RGB);  // the rest wants color
  const auto pose = estimate_board_pose(corners, cfg_.board, *camera_, cfg_.pose);
  ++stats_.frames;
  if (!pose) {
    std::string seen;
    for (const auto& c : corners) seen += (seen.empty() ? "" : ", ") + std::to_string(c.first);
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "board not found: markers [%s] seen, need %d", seen.c_str(),
                         cfg_.pose.min_markers);
  } else {
    ++stats_.found;
    publish_pose(msg->header, *pose);
    const auto now = Clock::now();
    if (rectified_period_ && (!last_rectified_ || now - *last_rectified_ >= *rectified_period_)) {
      last_rectified_ = now;
      image_pub_->publish(rgb_to_image(rectify(img, *pose, *camera_, cfg_.rectified), msg->header));
    }
  }

  // the ball
  std::optional<cv::Vec2d> ball;
  if (!walls_) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                         "no /maze/map yet: not looking for the ball (ros2 launch maze_cad_map cad_map.launch.py, or "
                         "perception.launch.py with_map:=true)");
  } else if (pose) {
    if (const auto found = locate_ball(img, *pose, *camera_, cfg_.ball, cfg_.rectified, &*walls_))
      ball = cv::Vec2d(found->x, found->y);
  }
  const auto est = filter_->step(seconds_of(msg->header.stamp), ball);
  if (!est) {  // not newer than the last frame
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "camera frame older than the last one, skipped");
    stats_.busy_s += std::chrono::duration<double>(Clock::now() - t0).count();
    return;
  }
  BallState out;
  out.header.stamp = msg->header.stamp;
  out.header.frame_id = board_frame_;
  out.x = est->x, out.y = est->y, out.vx = est->vx, out.vy = est->vy;
  out.position_covariance = est->position_covariance;
  out.tracking_ok = est->tracking_ok;
  state_pub_->publish(out);

  ++stats_.ball_frames;
  stats_.seen += est->tracking_ok;
  stats_.latency_ms.push_back((now() - rclcpp::Time(msg->header.stamp, get_clock()->get_clock_type())).seconds() * 1000);
  stats_.busy_s += std::chrono::duration<double>(Clock::now() - t0).count();
}

void BallTracker::publish_pose(const std_msgs::msg::Header& header, const BoardPose& pose) {
  const auto q = pose.quaternion();
  geometry_msgs::msg::PoseStamped out;
  out.header = header;
  out.pose.position.x = pose.t[0], out.pose.position.y = pose.t[1], out.pose.position.z = pose.t[2];
  out.pose.orientation.x = q[0], out.pose.orientation.y = q[1], out.pose.orientation.z = q[2], out.pose.orientation.w = q[3];
  pose_pub_->publish(out);
  if (tf_) {
    geometry_msgs::msg::TransformStamped tf;
    tf.header = header;
    tf.child_frame_id = board_frame_;
    tf.transform.translation.x = pose.t[0], tf.transform.translation.y = pose.t[1], tf.transform.translation.z = pose.t[2];
    tf.transform.rotation = out.pose.orientation;
    tf_->sendTransform(tf);
  }
}

void BallTracker::log_stats() {
  const Stats s = std::move(stats_);
  stats_ = Stats{};
  const double dt = std::chrono::duration<double>(Clock::now() - s.since).count();
  if (s.frames == 0) {
    RCLCPP_WARN(get_logger(), "no camera images received");
    return;
  }
  RCLCPP_INFO(get_logger(), "%.1f frames/s (wall clock), board found in %.0f%%, %.1f ms per frame", s.frames / dt,
              100.0 * s.found / s.frames, 1000 * s.busy_s / s.frames);
  if (s.ball_frames > 0) {
    auto lat = s.latency_ms;
    std::sort(lat.begin(), lat.end());
    const size_t n = lat.size();
    const double median = n % 2 ? lat[n / 2] : 0.5 * (lat[n / 2 - 1] + lat[n / 2]);
    RCLCPP_INFO(get_logger(), "ball tracked in %.0f%% of frames, capture-to-publish %.1f ms median, %.1f ms worst",
                100.0 * s.seen / s.ball_frames, median, lat.back());
  }
}

}  // namespace maze_perception_cpp

RCLCPP_COMPONENTS_REGISTER_NODE(maze_perception_cpp::BallTracker)
