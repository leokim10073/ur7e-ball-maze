#include <gtest/gtest.h>

#include <fstream>
#include <stdexcept>
#include <string>

#include <yaml-cpp/yaml.h>

#include "maze_perception_cpp/config.hpp"

using namespace maze_perception_cpp;

namespace {

const std::string kConfig = MAZE_PERCEPTION_CONFIG;

// the shipped yaml with one dotted key changed ("" value removes it), written to a temp file
std::string write_variant(const std::string& tag, const std::string& section, const std::string& key,
                          const std::string& value) {
  YAML::Node root = YAML::LoadFile(kConfig);
  if (key.empty()) {
    root.remove(section);
  } else {
    root[section][key] = value;
  }
  std::string path = ::testing::TempDir() + "perception_" + tag + ".yaml";
  std::ofstream(path) << root;
  return path;
}

void expect_rejected(const std::string& path, const std::string& key) {
  try {
    load_perception_config(path);
    FAIL() << "expected std::invalid_argument naming " << key;
  } catch (const std::invalid_argument& e) {
    EXPECT_NE(std::string(e.what()).find(key), std::string::npos) << e.what();
  }
}

}  // namespace

TEST(Config, LoadsPerceptionYaml) {
  const PerceptionConfig c = load_perception_config(kConfig);
  EXPECT_EQ(c.board.dictionary, "DICT_4X4_50");
  EXPECT_DOUBLE_EQ(c.board.marker_size, 0.036);
  EXPECT_EQ(c.board.markers.size(), 4u);
  EXPECT_EQ(c.board.markers.at(2), cv::Vec3d(0.121, -0.179, 0.0001));
  EXPECT_EQ(c.pose.min_markers, 3);
  EXPECT_DOUBLE_EQ(c.pose.max_reprojection_px, 4.0);
  EXPECT_EQ(c.rectified.size(), cv::Size(600, 600));
  EXPECT_DOUBLE_EQ(c.ball.radius, 0.0125);
  EXPECT_EQ(c.ball.floor, cv::Vec4d(-0.141, 0.141, -0.141, 0.141));
  EXPECT_EQ(c.tracking.max_rejects, 3);
}

TEST(Config, MarkerCornersOrder) {
  const PerceptionConfig c = load_perception_config(kConfig);
  const auto k = c.board.marker_corners(0);
  EXPECT_NEAR(k(0, 0), -0.139, 1e-12);
  EXPECT_NEAR(k(0, 1), 0.197, 1e-12);
  EXPECT_NEAR(k(0, 2), 0.0001, 1e-12);
  EXPECT_NEAR(k(2, 0), -0.103, 1e-12);
  EXPECT_NEAR(k(2, 1), 0.161, 1e-12);
  EXPECT_NEAR(k(2, 2), 0.0001, 1e-12);
}

TEST(Config, RejectsBadValues) {
  expect_rejected(write_variant("min_markers", "pose", "min_markers", "5"), "min_markers");
  expect_rejected(write_variant("min_score", "ball", "min_score", "1.5"), "min_score");
  expect_rejected(write_variant("max_rejects", "tracking", "max_rejects", "0"), "max_rejects");
  expect_rejected(write_variant("no_ball", "ball", "", ""), "ball");
}
