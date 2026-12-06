// The component in-process: a SingleThreadedExecutor with the tracker and a test node that plays
// camera and map server and listens to the outputs.
#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <memory>
#include <optional>
#include <stdexcept>
#include <vector>

#include <opencv2/imgproc.hpp>
#include <rclcpp/rclcpp.hpp>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <maze_interfaces/msg/ball_state.hpp>
#include <maze_interfaces/msg/maze_map.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <tf2_msgs/msg/tf_message.hpp>

#include "golden.hpp"
#include "maze_perception_cpp/ball_tracker.hpp"
#include "maze_perception_cpp/image.hpp"

using namespace maze_perception_cpp;
using namespace std::chrono_literals;
using maze_interfaces::msg::BallState;
using maze_interfaces::msg::MazeMap;
using sensor_msgs::msg::CameraInfo;
using sensor_msgs::msg::Image;

namespace {

Image make_image(const cv::Mat& m, const std::string& encoding, int step_pad = 0) {
  Image msg;
  msg.height = m.rows;
  msg.width = m.cols;
  msg.encoding = encoding;
  msg.step = m.cols * m.channels() + step_pad;
  msg.data.assign(static_cast<size_t>(msg.step) * m.rows, 0xAA);
  for (int r = 0; r < m.rows; ++r)
    std::copy(m.ptr(r), m.ptr(r) + m.cols * m.channels(), msg.data.begin() + static_cast<size_t>(r) * msg.step);
  return msg;
}

class Node : public ::testing::Test {
 protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  // ipc: both nodes with intra-process communication, as in Task 7's component container
  void start(std::vector<rclcpp::Parameter> params = {}, bool ipc = false) {
    c_ = load_case("level");
    params.emplace_back("config", std::string(MAZE_PERCEPTION_CONFIG));
    rclcpp::NodeOptions opts;
    opts.parameter_overrides(params).use_intra_process_comms(ipc);
    tracker_ = std::make_shared<BallTracker>(opts);
    tester_ = std::make_shared<rclcpp::Node>("tester", rclcpp::NodeOptions().use_intra_process_comms(ipc));
    rclcpp::QoS sensor(1);
    sensor.best_effort();
    rclcpp::QoS latched(1);
    latched.reliable().transient_local();
    rclcpp::PublisherOptions no_ipc;  // non-volatile durability is not allowed intra-process
    no_ipc.use_intra_process_comm = rclcpp::IntraProcessSetting::Disable;
    info_pub_ = tester_->create_publisher<CameraInfo>("/camera/camera_info", sensor);
    image_pub_ = tester_->create_publisher<Image>("/camera/image_raw", sensor);
    map_pub_ = tester_->create_publisher<MazeMap>("/maze/map", latched, no_ipc);
    state_sub_ = tester_->create_subscription<BallState>("/ball/state", sensor,
                                                         [this](BallState::ConstSharedPtr m) { states_.push_back(*m); });
    pose_sub_ = tester_->create_subscription<geometry_msgs::msg::PoseStamped>(
        "/perception/board_pose", 10, [this](geometry_msgs::msg::PoseStamped::ConstSharedPtr m) { poses_.push_back(*m); });
    board_image_sub_ = tester_->create_subscription<Image>(
        "/perception/board_image", 1, [this](Image::ConstSharedPtr m) { board_images_.push_back(m); });
    tf_sub_ = tester_->create_subscription<tf2_msgs::msg::TFMessage>(
        "/tf", 100, [this](tf2_msgs::msg::TFMessage::ConstSharedPtr m) { tfs_.push_back(*m); });
    exec_.add_node(tracker_);
    exec_.add_node(tester_);
    // wait for discovery both ways: best effort drops what it cannot yet deliver
    ASSERT_TRUE(spin_until([this] {
      return info_pub_->get_subscription_count() > 0 && image_pub_->get_subscription_count() > 0 &&
             map_pub_->get_subscription_count() > 0;
    }, 10s));
  }

  void TearDown() override {
    if (tracker_) exec_.remove_node(tracker_);
    if (tester_) exec_.remove_node(tester_);
  }

  template <class F>
  bool spin_until(F done, std::chrono::nanoseconds timeout) {
    const auto end = std::chrono::steady_clock::now() + timeout;
    while (!done()) {
      if (std::chrono::steady_clock::now() > end) return false;
      exec_.spin_some(5ms);
    }
    return true;
  }

  void spin_for(std::chrono::nanoseconds d) { spin_until([] { return false; }, d); }

  CameraInfo info() const {
    CameraInfo m;
    m.width = c_.width;
    m.height = c_.height;
    m.distortion_model = "plumb_bob";
    for (int i = 0; i < 9; ++i) m.k[i] = c_.K.at<double>(i / 3, i % 3);
    for (int i = 0; i < c_.D.cols; ++i) m.d.push_back(c_.D.at<double>(0, i));
    return m;
  }

  Image image(double stamp_s) const {
    cv::Mat rgb;
    cv::cvtColor(c_.image_bgr, rgb, cv::COLOR_BGR2RGB);
    Image m = make_image(rgb, "rgb8");
    m.header.stamp = rclcpp::Time(static_cast<int64_t>(stamp_s * 1e9));
    m.header.frame_id = "camera_optical";
    return m;
  }

  MazeMap map() const {
    MazeMap m;
    m.header.frame_id = "maze_board";
    m.source = "cad:L1";
    auto& g = m.walls;
    g.header.frame_id = "maze_board";
    g.info.width = c_.walls.cols;
    g.info.height = c_.walls.rows;
    g.info.resolution = c_.walls_resolution;
    g.info.origin.position.x = c_.walls_origin[0];
    g.info.origin.position.y = c_.walls_origin[1];
    for (int r = 0; r < c_.walls.rows; ++r)
      for (int col = 0; col < c_.walls.cols; ++col) g.data.push_back(c_.walls.at<uint8_t>(r, col) ? 100 : 0);
    return m;
  }

  GoldenCase c_;
  std::shared_ptr<BallTracker> tracker_;
  std::shared_ptr<rclcpp::Node> tester_;
  rclcpp::executors::SingleThreadedExecutor exec_;
  rclcpp::Publisher<CameraInfo>::SharedPtr info_pub_;
  rclcpp::Publisher<Image>::SharedPtr image_pub_;
  rclcpp::Publisher<MazeMap>::SharedPtr map_pub_;
  rclcpp::Subscription<BallState>::SharedPtr state_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pose_sub_;
  rclcpp::Subscription<Image>::SharedPtr board_image_sub_;
  rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr tf_sub_;
  std::vector<Image::ConstSharedPtr> board_images_;
  std::vector<tf2_msgs::msg::TFMessage> tfs_;
  std::vector<BallState> states_;
  std::vector<geometry_msgs::msg::PoseStamped> poses_;
};

TEST_F(Node, ImageToRgbEncodings) {
  cv::Mat rgb(3, 4, CV_8UC3);
  cv::randu(rgb, 0, 256);
  // rgb8 with a padded step
  const Image padded = make_image(rgb, "rgb8", 5);  // the result is a view of it
  cv::Mat got = image_to_rgb(padded);
  ASSERT_EQ(got.type(), CV_8UC3);
  EXPECT_EQ(cv::norm(got, rgb, cv::NORM_INF), 0);
  // bgr8
  cv::Mat bgr;
  cv::cvtColor(rgb, bgr, cv::COLOR_RGB2BGR);
  EXPECT_EQ(cv::norm(image_to_rgb(make_image(bgr, "bgr8", 2)), rgb, cv::NORM_INF), 0);
  // bgra8 / rgba8 drop alpha
  cv::Mat bgra, rgba;
  cv::cvtColor(rgb, bgra, cv::COLOR_RGB2BGRA);
  cv::cvtColor(rgb, rgba, cv::COLOR_RGB2RGBA);
  EXPECT_EQ(cv::norm(image_to_rgb(make_image(bgra, "bgra8", 3)), rgb, cv::NORM_INF), 0);
  EXPECT_EQ(cv::norm(image_to_rgb(make_image(rgba, "rgba8")), rgb, cv::NORM_INF), 0);
  // mono8 stays one channel
  cv::Mat gray(3, 4, CV_8UC1);
  cv::randu(gray, 0, 256);
  const Image mono = make_image(gray, "mono8", 1);
  cv::Mat g = image_to_rgb(mono);
  ASSERT_EQ(g.type(), CV_8UC1);
  EXPECT_EQ(cv::norm(g, gray, cv::NORM_INF), 0);
  // anything else, and data too short
  EXPECT_THROW(image_to_rgb(make_image(rgb, "yuv422")), std::invalid_argument);
  Image shortmsg = make_image(rgb, "rgb8");
  shortmsg.data.resize(5);
  EXPECT_THROW(image_to_rgb(shortmsg), std::invalid_argument);
}

TEST_F(Node, PublishesPoseAndBallState) {
  start();
  ASSERT_TRUE(c_.pose_found && c_.ball.has_value());
  map_pub_->publish(map());
  spin_for(300ms);  // the map before the image, so the ball is looked for
  // best effort: send again until the frame arrives
  const bool got = spin_until([this] {
    info_pub_->publish(info());
    image_pub_->publish(image(12.5));
    exec_.spin_some(50ms);
    return !states_.empty() && !poses_.empty();
  }, 5s);
  ASSERT_TRUE(got);
  const auto& p = poses_.front();
  EXPECT_EQ(rclcpp::Time(p.header.stamp).nanoseconds(), 12500000000);
  const double dx = (p.pose.position.x - c_.t.at<double>(0)) * 1000, dy = (p.pose.position.y - c_.t.at<double>(1)) * 1000,
               dz = (p.pose.position.z - c_.t.at<double>(2)) * 1000;
  const auto& s = states_.front();
  const double bx = (s.x - c_.ball->x) * 1000, by = (s.y - c_.ball->y) * 1000;
  std::printf("[numbers] pose err %+.3f %+.3f %+.3f mm  ball err %+.3f %+.3f mm\n", dx, dy, dz, bx, by);
  EXPECT_LT(std::sqrt(dx * dx + dy * dy + dz * dz), 1.0);
  EXPECT_EQ(rclcpp::Time(s.header.stamp).nanoseconds(), 12500000000);
  EXPECT_EQ(s.header.frame_id, "maze_board");
  EXPECT_TRUE(s.tracking_ok);
  EXPECT_LT(std::abs(bx), 1.0);
  EXPECT_LT(std::abs(by), 1.0);
}

TEST_F(Node, MapArrivesLate) {
  start();
  info_pub_->publish(info());
  spin_for(200ms);
  ASSERT_TRUE(spin_until([this] {
    image_pub_->publish(image(1.0));
    exec_.spin_some(50ms);
    return !states_.empty();
  }, 5s));
  EXPECT_FALSE(states_.front().tracking_ok);
  map_pub_->publish(map());
  spin_for(300ms);
  states_.clear();
  double t = 2.0;
  ASSERT_TRUE(spin_until([&] {
    image_pub_->publish(image(t += 0.1));
    exec_.spin_some(50ms);
    return !states_.empty();
  }, 5s));
  EXPECT_TRUE(states_.back().tracking_ok);
}

TEST_F(Node, OlderFrameSkipped) {
  start();
  info_pub_->publish(info());
  spin_for(200ms);
  ASSERT_TRUE(spin_until([this] {
    image_pub_->publish(image(2.0));
    exec_.spin_some(50ms);
    return !states_.empty();
  }, 5s));
  // the frame is resent until it arrives (best effort); a repeat of a stamp is skipped too
  for (int i = 0; i < 3; ++i) {
    image_pub_->publish(image(1.0));
    spin_for(100ms);
  }
  spin_for(300ms);
  EXPECT_EQ(states_.size(), 1u);
}

TEST_F(Node, SurvivesMalformedInput) {
  start();
  map_pub_->publish(map());
  spin_for(300ms);
  // a camera_info with K all zeros and a 3-long d, then a frame under it, and a frame whose data is short
  CameraInfo bad = info();
  bad.k.fill(0.0);
  bad.d = {0.1, 0.2, 0.3};
  Image shortimg = image(1.0);
  shortimg.data.resize(7);
  for (int i = 0; i < 5; ++i) {
    info_pub_->publish(bad);
    image_pub_->publish(image(1.0 + i));
    image_pub_->publish(shortimg);
    spin_for(100ms);
  }
  // still alive: a good camera_info and frame are processed
  states_.clear();
  double t = 10.0;
  const bool got = spin_until([&] {
    info_pub_->publish(info());
    image_pub_->publish(image(t += 0.1));
    exec_.spin_some(50ms);
    return !states_.empty() && states_.back().tracking_ok;
  }, 5s);
  EXPECT_TRUE(got);
}

TEST_F(Node, NoCameraInfoNoOutput) {
  start();
  for (int i = 0; i < 5; ++i) {
    image_pub_->publish(image(1.0 + i));
    spin_for(100ms);
  }
  spin_for(1s);
  EXPECT_TRUE(states_.empty());
  EXPECT_TRUE(poses_.empty());
}


TEST_F(Node, ConfigParameterIsUsed) {
  // the given config is read (not the default, which is looked up only when `config` is empty)
  rclcpp::NodeOptions opts;
  opts.append_parameter_override("config", std::string("/nonexistent/perception.yaml"));
  EXPECT_ANY_THROW(BallTracker{opts});
}

TEST_F(Node, ConstructsWithIntraProcess) {
  start({}, true);
  map_pub_->publish(map());
  spin_for(300ms);
  double t = 1.0;
  ASSERT_TRUE(spin_until([&] {
    info_pub_->publish(info());
    image_pub_->publish(image(t += 0.1));
    exec_.spin_some(50ms);
    return !states_.empty() && states_.back().tracking_ok;
  }, 5s));
  EXPECT_TRUE(states_.back().tracking_ok);
}

TEST_F(Node, DoesNotWriteToTheImage) {
  start({}, true);  // intra-process: the camera's message object itself reaches the node
  std::vector<Image::ConstSharedPtr> seen;
  auto spy = tester_->create_subscription<Image>("/camera/image_raw", rclcpp::QoS(1).best_effort(),
                                                 [&](Image::ConstSharedPtr m) { seen.push_back(m); });
  map_pub_->publish(map());
  spin_for(300ms);
  const Image original = image(5.0);
  ASSERT_TRUE(spin_until([&] {
    info_pub_->publish(info());
    image_pub_->publish(std::make_unique<Image>(original));
    exec_.spin_some(50ms);
    return !states_.empty() && !seen.empty();
  }, 5s));
  EXPECT_TRUE(states_.back().tracking_ok);  // it did process the frame
  for (const auto& m : seen) EXPECT_EQ(m->data, original.data);
}

TEST_F(Node, PublishesBoardImage) {
  start();
  info_pub_->publish(info());
  spin_for(200ms);
  image_pub_->publish(image(1.0));
  exec_.spin_some(10ms);
  image_pub_->publish(image(1.1));  // within 50 ms of the first: throttled at rectified_rate 5
  spin_for(600ms);
  ASSERT_EQ(board_images_.size(), 1u);
  const cv::Size want = load_perception_config(MAZE_PERCEPTION_CONFIG).rectified.size();
  EXPECT_EQ(board_images_[0]->encoding, "rgb8");
  EXPECT_EQ(static_cast<int>(board_images_[0]->width), want.width);
  EXPECT_EQ(static_cast<int>(board_images_[0]->height), want.height);
  EXPECT_EQ(rclcpp::Time(board_images_[0]->header.stamp).nanoseconds(), 1000000000);
}

TEST_F(Node, BroadcastsTf) {
  start();
  ASSERT_TRUE(spin_until([this] {
    info_pub_->publish(info());
    image_pub_->publish(image(1.0));
    exec_.spin_some(50ms);
    return !tfs_.empty();
  }, 5s));
  const auto& t = tfs_.front().transforms.at(0);
  EXPECT_EQ(t.child_frame_id, "maze_board");
  EXPECT_EQ(t.header.frame_id, "camera_optical");
}

TEST_F(Node, BallRadiusOverride) {
  start({rclcpp::Parameter("ball_radius", 0.0125)});
  EXPECT_DOUBLE_EQ(tracker_->get_parameter("ball_radius").as_double(), 0.0125);
  map_pub_->publish(map());
  spin_for(300ms);
  double t = 1.0;
  ASSERT_TRUE(spin_until([&] {
    info_pub_->publish(info());
    image_pub_->publish(image(t += 0.1));
    exec_.spin_some(50ms);
    return !states_.empty() && states_.back().tracking_ok;
  }, 5s));
  EXPECT_LT(std::abs(states_.back().x - c_.ball->x) * 1000, 1.0);
  EXPECT_LT(std::abs(states_.back().y - c_.ball->y) * 1000, 1.0);
}

}  // namespace
